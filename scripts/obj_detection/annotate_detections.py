#!/usr/bin/env python3
"""
Annotation GUI for reviewing YOLO vs VPU detections side-by-side.

Smart frame scheduling — user just presses T/F/P, the system picks what to show next:
  Level 1 (coarse scan): big steps (1/20 of total) to find clusters.
           If a full pass finds nothing, shifts by half-step and rescans.
  Level 2 (exploit + explore): small steps around discovered clusters,
           mixed with medium exploration jumps into unvisited territory.

Frame mode (default):  T/F/P labels the whole frame at once.
Detail mode (D key):   Cycle through individual YOLO detections within a frame,
                       label each one T/F separately. For frames with mixed TP+FP.

Labels written to CSV:
  tp  — true positive (real trash)
  fp  — false positive (not trash)
  ps  — passed / no objects (negative frame, not used for training)
  ""  — unlabeled (not yet visited)

State is reconstructed from the CSV on every launch — stop and resume anytime.

Keyboard shortcuts (frame mode):
  T  → True (tp) all detections in this frame
  F  → False (fp) all detections in this frame
  P  → Pass (ps) — negative frame
  D  → Enter detail mode for this frame
  B  → Go back to the previous frame shown
  Q  → Save and quit

Keyboard shortcuts (detail mode):
  T  → Label current detection tp
  F  → Label current detection fp
  P  → Skip current detection
  D / Escape → Exit detail mode, return to frame mode
  (auto-advances to next detection; exits when all done)

Dependencies:  pip install opencv-python numpy

Usage:
  python scripts/annotate_detections.py --eval-dir data/0404/eval_output
"""

import argparse
import csv
import random
import sys
from collections import OrderedDict
from pathlib import Path

import cv2
import numpy as np


# ── Layout constants ──────────────────────────────────────────────────────────
PANEL_MAX_W = 480
PANEL_MAX_H = 400
GAP = 4
BTN_H = 50
HEADER_H = 36
FONT = cv2.FONT_HERSHEY_SIMPLEX


# ── CSV helpers ───────────────────────────────────────────────────────────────

def load_csv(csv_path):
    rows = []
    with open(csv_path, "r") as f:
        for row in csv.DictReader(f):
            rows.append(row)
    return rows


def save_csv(csv_path, rows, fieldnames):
    with open(csv_path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def get_frame_indices(rows):
    seen = OrderedDict()
    for row in rows:
        idx = int(row["frame_idx"])
        if idx not in seen:
            seen[idx] = True
    return list(seen.keys())


def get_frame_rows(rows, frame_idx, source=None):
    """Get all CSV rows for a frame, optionally filtered by source."""
    out = []
    for row in rows:
        if int(row["frame_idx"]) == frame_idx:
            if source is None or row.get("source") == source:
                out.append(row)
    return out


def get_frame_label(rows, frame_idx):
    """Get the frame-level label (from first yolo row, or first row)."""
    for row in rows:
        if int(row["frame_idx"]) == frame_idx and row.get("source") == "yolo":
            return row.get("label", "").strip()
    for row in rows:
        if int(row["frame_idx"]) == frame_idx:
            return row.get("label", "").strip()
    return ""


def set_frame_label(rows, frame_idx, label):
    """Set label for ALL rows (yolo + vpu) belonging to this frame."""
    for row in rows:
        if int(row["frame_idx"]) == frame_idx:
            row["label"] = label


def set_row_label(row, label):
    """Set label for a single CSV row."""
    row["label"] = label


# ── Smart frame scheduler ────────────────────────────────────────────────────

class FrameScheduler:
    """Picks the next frame to annotate using a coarse-to-fine strategy."""

    def __init__(self, frame_indices: list, labeled: dict):
        self.frames = frame_indices
        self.N = len(frame_indices)
        self.idx_set = set(frame_indices)
        self.pos_of = {f: i for i, f in enumerate(frame_indices)}

        self.labeled = dict(labeled)
        self.hits = sorted(
            [f for f, l in self.labeled.items() if l in ("tp", "fp")],
            key=lambda f: self.pos_of.get(f, 0),
        )

        self.big_step = max(1, self.N // 20)
        self.med_step = max(1, self.N // 60)
        self.exploit_radius = 5

        self._coarse_offset = random.randint(0, max(0, self.N - 1))
        self._coarse_cursor = 0
        self._explore_cursor = random.randint(0, max(0, self.N - 1))
        self._exploit_queue = []
        self._explore_counter = 0
        self._level2_initialized = False

        self.history = []
        self._detect_level()

    def _detect_level(self):
        coarse_slots = set()
        for off in range(0, self.N, self.big_step):
            coarse_slots.add(self.frames[off % self.N])
        labeled_coarse = sum(1 for f in coarse_slots if f in self.labeled)
        if labeled_coarse >= len(coarse_slots) or self.hits:
            self._level = 2
            self._init_level2()
        else:
            self._level = 1
            self._coarse_cursor = 0
            for i in range(0, self.N, self.big_step):
                f = self.frames[(i + self._coarse_offset) % self.N]
                if f not in self.labeled:
                    self._coarse_cursor = i
                    break

    def _init_level2(self):
        if self._level2_initialized:
            return
        self._level2_initialized = True
        self._rebuild_exploit_queue()

    def _rebuild_exploit_queue(self):
        candidates = set()
        for hit in self.hits:
            hp = self.pos_of[hit]
            for delta in range(-self.exploit_radius, self.exploit_radius + 1):
                p = (hp + delta) % self.N
                f = self.frames[p]
                if f not in self.labeled:
                    candidates.add(p)
        self._exploit_queue = sorted(candidates)

    def record_label(self, frame_idx, label):
        """label should be 'tp', 'fp', or 'ps'."""
        self.labeled[frame_idx] = label
        if label in ("tp", "fp") and frame_idx not in self.hits:
            self.hits.append(frame_idx)
            self.hits.sort(key=lambda f: self.pos_of.get(f, 0))
            if self._level == 1:
                self._level = 2
                self._init_level2()
            else:
                self._rebuild_exploit_queue()

    def _find_unlabeled(self, start_pos, max_tries=0):
        if max_tries == 0:
            max_tries = self.N
        for _ in range(max_tries):
            f = self.frames[start_pos % self.N]
            if f not in self.labeled:
                return start_pos % self.N
            start_pos += 1
        return None

    def next_frame(self):
        if self._level == 1:
            return self._next_level1()
        return self._next_level2()

    def _next_level1(self):
        attempts = 0
        while attempts < 3:
            for _ in range(self.N // self.big_step + 1):
                pos = (self._coarse_cursor + self._coarse_offset) % self.N
                self._coarse_cursor += self.big_step
                p = self._find_unlabeled(pos)
                if p is not None:
                    return self.frames[p]
            self._coarse_offset += self.big_step // 2
            self._coarse_cursor = 0
            attempts += 1
        return self._any_unlabeled()

    def _next_level2(self):
        self._explore_counter += 1
        if self._explore_counter % 4 != 0:
            f = self._next_exploit()
            if f is not None:
                return f
        f = self._next_explore()
        if f is not None:
            return f
        f = self._next_exploit()
        if f is not None:
            return f
        return self._any_unlabeled()

    def _next_exploit(self):
        while self._exploit_queue:
            pos = self._exploit_queue.pop(0)
            f = self.frames[pos % self.N]
            if f not in self.labeled:
                return f
        self._rebuild_exploit_queue()
        while self._exploit_queue:
            pos = self._exploit_queue.pop(0)
            f = self.frames[pos % self.N]
            if f not in self.labeled:
                return f
        return None

    def _next_explore(self):
        start = self._explore_cursor
        for _ in range(self.N // self.med_step + 1):
            pos = self._explore_cursor % self.N
            self._explore_cursor += self.med_step
            p = self._find_unlabeled(pos)
            if p is not None:
                return self.frames[p]
            if self._explore_cursor - start > self.N:
                break
        return None

    def _any_unlabeled(self):
        for f in self.frames:
            if f not in self.labeled:
                return f
        return None


# ── Drawing helpers ───────────────────────────────────────────────────────────

def resize_to_fit(img, max_w, max_h):
    h, w = img.shape[:2]
    if w <= max_w and h <= max_h:
        return img
    scale = min(max_w / w, max_h / h)
    return cv2.resize(img, (int(w * scale), int(h * scale)), interpolation=cv2.INTER_AREA)


def make_panel(img, title, max_w, max_h):
    resized = resize_to_fit(img, max_w, max_h)
    rh, rw = resized.shape[:2]
    panel = np.zeros((HEADER_H + max_h, max_w, 3), dtype=np.uint8)
    cv2.putText(panel, title, (8, HEADER_H - 10), FONT, 0.5, (200, 200, 200), 1)
    y_off = HEADER_H + (max_h - rh) // 2
    x_off = (max_w - rw) // 2
    panel[y_off:y_off + rh, x_off:x_off + rw] = resized
    return panel


def draw_buttons(canvas_w, current_label, detail_mode=False):
    bar = np.zeros((BTN_H, canvas_w, 3), dtype=np.uint8)
    if detail_mode:
        buttons = [
            ("T: True (tp)", "tp", (0, 140, 0)),
            ("F: False (fp)", "fp", (0, 0, 180)),
            ("D: Exit detail", "exit", (140, 100, 0)),
        ]
    else:
        buttons = [
            ("T: True (tp)", "tp", (0, 140, 0)),
            ("F: False (fp)", "fp", (0, 0, 180)),
            ("P: Pass (ps)", "ps", (100, 100, 100)),
        ]
    btn_w = canvas_w // len(buttons)
    for i, (text, val, base_color) in enumerate(buttons):
        x1 = i * btn_w
        x2 = x1 + btn_w - 2
        active = (current_label == val)
        if active:
            color = tuple(min(255, c + 80) for c in base_color)
            cv2.rectangle(bar, (x1, 0), (x2, BTN_H - 1), color, -1)
            text_color = (255, 255, 255)
        else:
            cv2.rectangle(bar, (x1, 0), (x2, BTN_H - 1), base_color, -1)
            text_color = (200, 200, 200)
        tw = cv2.getTextSize(text, FONT, 0.45, 1)[0][0]
        tx = x1 + (btn_w - tw) // 2
        cv2.putText(bar, text, (tx, BTN_H - 16), FONT, 0.45, text_color, 1)
    return bar


def draw_detail_bbox(raw_img, det_row, det_cursor, det_total, max_w, max_h):
    """Draw the raw image with ONE detection highlighted, others dimmed."""
    vis = raw_img.copy()

    # Highlight the active detection
    x1 = int(float(det_row["x1"]))
    y1 = int(float(det_row["y1"]))
    x2 = int(float(det_row["x2"]))
    y2 = int(float(det_row["y2"]))
    lbl = det_row.get("label", "").strip()
    cls = det_row.get("class_name", "?")
    conf = det_row.get("confidence", "?")

    # Thick highlight box
    cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 255, 255), 2)
    tag = f"[{det_cursor+1}/{det_total}] {cls} {conf}"
    if lbl:
        tag += f" ({lbl})"
    cv2.putText(vis, tag, (x1, max(12, y1 - 4)), FONT, 0.38, (0, 255, 255), 1)

    title = f"DETAIL {det_cursor+1}/{det_total}  |  T=tp  F=fp  D=exit"
    return make_panel(vis, title, max_w, max_h)


def render_frame(vpu_img, yolo_img, frame_idx, scheduler, current_label):
    left = make_panel(vpu_img, "VPU (on-device)", PANEL_MAX_W, PANEL_MAX_H)
    right = make_panel(yolo_img, "YOLO (host .pt)", PANEL_MAX_W, PANEL_MAX_H)

    sep = np.zeros((left.shape[0], GAP, 3), dtype=np.uint8)
    body = np.hstack([left, sep, right])
    canvas_w = body.shape[1]

    n_labeled = sum(1 for l in scheduler.labeled.values() if l in ("tp", "fp", "ps"))
    n_tp = sum(1 for l in scheduler.labeled.values() if l == "tp")
    n_fp = sum(1 for l in scheduler.labeled.values() if l == "fp")
    n_ps = sum(1 for l in scheduler.labeled.values() if l == "ps")
    n_total = scheduler.N
    level = scheduler._level
    n_hits = len(scheduler.hits)

    status_h = 28
    status = np.zeros((status_h, canvas_w, 3), dtype=np.uint8)
    label_str = f"[{current_label}]" if current_label else "[--]"
    info = (f"Frame {frame_idx}  {label_str}  |  "
            f"L{level} hits:{n_hits} done:{n_labeled}/{n_total} "
            f"(tp:{n_tp} fp:{n_fp} ps:{n_ps})  |  "
            f"T/F/P/D  B=Back  Q=Quit")
    cv2.putText(status, info, (8, status_h - 8), FONT, 0.33, (180, 180, 180), 1)

    buttons = draw_buttons(canvas_w, current_label)
    return np.vstack([status, body, buttons])


def render_detail(raw_img, det_row, det_cursor, det_total, frame_idx, scheduler):
    """Render detail mode: single highlighted detection on raw image."""
    detail_panel = draw_detail_bbox(raw_img, det_row, det_cursor, det_total,
                                    PANEL_MAX_W * 2 + GAP, PANEL_MAX_H)
    canvas_w = detail_panel.shape[1]

    n_labeled = sum(1 for l in scheduler.labeled.values() if l in ("tp", "fp", "ps"))
    n_total = scheduler.N

    status_h = 28
    status = np.zeros((status_h, canvas_w, 3), dtype=np.uint8)
    cls = det_row.get("class_name", "?")
    conf = det_row.get("confidence", "?")
    lbl = det_row.get("label", "").strip() or "--"
    info = (f"DETAIL MODE  Frame {frame_idx}  det {det_cursor+1}/{det_total}  "
            f"{cls} conf:{conf} [{lbl}]  |  done:{n_labeled}/{n_total}")
    cv2.putText(status, info, (8, status_h - 8), FONT, 0.33, (180, 180, 180), 1)

    det_label = det_row.get("label", "").strip()
    buttons = draw_buttons(canvas_w, det_label, detail_mode=True)
    return np.vstack([status, detail_panel, buttons])


# ── Main ──────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(description="Annotate detections: VPU vs YOLO side-by-side.")
    parser.add_argument("--eval-dir", required=True,
                        help="Path to eval output dir (containing raw/, bbox_vpu/, bbox_yolo/, detections.csv)")
    args = parser.parse_args()

    eval_dir = Path(args.eval_dir)
    csv_path = eval_dir / "detections.csv"
    raw_dir = eval_dir / "raw"
    bbox_vpu_dir = eval_dir / "bbox_vpu"
    bbox_yolo_dir = eval_dir / "bbox_yolo"

    for p in [csv_path, bbox_vpu_dir, bbox_yolo_dir]:
        if not p.exists():
            print(f"Missing: {p}", file=sys.stderr)
            sys.exit(1)

    rows = load_csv(csv_path)
    fieldnames = list(rows[0].keys()) if rows else []
    frame_indices = get_frame_indices(rows)

    if not frame_indices:
        print("No frames found in CSV.")
        return

    # Reconstruct labeled state from CSV
    labeled = {}
    for fidx in frame_indices:
        lbl = get_frame_label(rows, fidx)
        if lbl:
            labeled[fidx] = lbl

    scheduler = FrameScheduler(frame_indices, labeled)

    frame_idx = scheduler.next_frame()
    if frame_idx is None:
        print("All frames are already annotated!")
        return

    win_name = "Annotate Detections"
    cv2.namedWindow(win_name, cv2.WINDOW_AUTOSIZE)

    n_already = sum(1 for l in labeled.values() if l in ("tp", "fp", "ps"))
    print(f"Loaded {scheduler.N} frames ({n_already} already annotated).")
    print(f"Starting level {scheduler._level}, big_step={scheduler.big_step}, med_step={scheduler.med_step}")
    print("Keys: T=True  F=False  P=Pass  D=Detail  B=Back  Q=Quit")

    unsaved_changes = 0

    while frame_idx is not None:
        fname = f"frame_{frame_idx:05d}.png"

        vpu_img = cv2.imread(str(bbox_vpu_dir / fname))
        yolo_img = cv2.imread(str(bbox_yolo_dir / fname))
        raw_img = cv2.imread(str(raw_dir / fname)) if raw_dir.exists() else None

        if vpu_img is None:
            vpu_img = np.zeros((240, 320, 3), dtype=np.uint8)
            cv2.putText(vpu_img, "VPU: image missing", (10, 120), FONT, 0.4, (128, 128, 128), 1)
        if yolo_img is None:
            yolo_img = np.zeros((240, 320, 3), dtype=np.uint8)
            cv2.putText(yolo_img, "YOLO: image missing", (10, 120), FONT, 0.4, (128, 128, 128), 1)

        current_label = get_frame_label(rows, frame_idx)
        canvas = render_frame(vpu_img, yolo_img, frame_idx, scheduler, current_label)
        cv2.imshow(win_name, canvas)

        key = cv2.waitKey(0) & 0xFF

        # ── Frame-level labels ──
        if key == ord("t"):
            set_frame_label(rows, frame_idx, "tp")
            scheduler.history.append(frame_idx)
            scheduler.record_label(frame_idx, "tp")
            unsaved_changes += 1
            frame_idx = scheduler.next_frame()

        elif key == ord("f"):
            set_frame_label(rows, frame_idx, "fp")
            scheduler.history.append(frame_idx)
            scheduler.record_label(frame_idx, "fp")
            unsaved_changes += 1
            frame_idx = scheduler.next_frame()

        elif key == ord("p") or key == 32:  # P or Space
            set_frame_label(rows, frame_idx, "ps")
            scheduler.history.append(frame_idx)
            scheduler.record_label(frame_idx, "ps")
            unsaved_changes += 1
            frame_idx = scheduler.next_frame()

        elif key == ord("b") or key == 8:  # B or Backspace
            if scheduler.history:
                frame_idx = scheduler.history.pop()

        elif key == ord("d"):
            # ── Enter detail mode ──
            yolo_rows = get_frame_rows(rows, frame_idx, source="yolo")
            if not yolo_rows:
                # No yolo detections — nothing to detail
                continue
            if raw_img is None:
                # Need raw image for detail view
                continue

            det_cursor = 0
            in_detail = True

            while in_detail and det_cursor < len(yolo_rows):
                det_row = yolo_rows[det_cursor]
                canvas = render_detail(raw_img, det_row, det_cursor, len(yolo_rows),
                                       frame_idx, scheduler)
                cv2.imshow(win_name, canvas)
                dkey = cv2.waitKey(0) & 0xFF

                if dkey == ord("t"):
                    set_row_label(det_row, "tp")
                    unsaved_changes += 1
                    det_cursor += 1

                elif dkey == ord("f"):
                    set_row_label(det_row, "fp")
                    unsaved_changes += 1
                    det_cursor += 1

                elif dkey == ord("p") or dkey == 32:
                    # Skip this detection, leave its label as-is
                    det_cursor += 1

                elif dkey == ord("d") or dkey == 27:  # D or Escape exits detail
                    in_detail = False

                elif dkey == ord("b") or dkey == 8:  # Back within detail
                    det_cursor = max(0, det_cursor - 1)

                elif dkey == ord("q"):
                    in_detail = False
                    # Also quit the main loop
                    save_csv(csv_path, rows, fieldnames)
                    cv2.destroyAllWindows()
                    _print_summary(rows)
                    return

            # After detail mode, determine frame-level label from individual labels
            det_labels = [r.get("label", "").strip() for r in yolo_rows]
            if any(l == "tp" for l in det_labels):
                # Frame has at least one TP — treat as a hit for scheduling
                scheduler.record_label(frame_idx, "tp")
            elif any(l == "fp" for l in det_labels):
                scheduler.record_label(frame_idx, "fp")
            else:
                scheduler.record_label(frame_idx, "ps")

            scheduler.history.append(frame_idx)
            unsaved_changes += 1
            frame_idx = scheduler.next_frame()

        elif key == ord("q") or key == 27:  # Q or Escape
            break

        # Auto-save every 20 changes
        if unsaved_changes >= 20:
            save_csv(csv_path, rows, fieldnames)
            unsaved_changes = 0

    # Final save
    save_csv(csv_path, rows, fieldnames)
    cv2.destroyAllWindows()
    _print_summary(rows)


def _print_summary(rows):
    tp_count = sum(1 for r in rows if r.get("label", "").strip() == "tp")
    fp_count = sum(1 for r in rows if r.get("label", "").strip() == "fp")
    ps_count = sum(1 for r in rows if r.get("label", "").strip() == "ps")
    unlabeled = sum(1 for r in rows if not r.get("label", "").strip())
    print(f"\n  tp: {tp_count}  fp: {fp_count}  ps: {ps_count}  unlabeled: {unlabeled}")


if __name__ == "__main__":
    main()
