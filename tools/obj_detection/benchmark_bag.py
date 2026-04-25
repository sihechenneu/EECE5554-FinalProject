#!/usr/bin/env python3
"""
Full confusion-matrix annotation + benchmark for YOLO model evaluation.

Takes the output of eval_bag_detections.py (--eval-dir) and lets a human
assign one of four ground-truth labels to every frame:

  tp  — YOLO fired, object IS real trash           (True Positive)
  fp  — YOLO fired, object is NOT trash            (False Positive)
  fn  — YOLO was silent, but trash WAS present     (False Negative)
  tn  — YOLO was silent, nothing was there         (True Negative)
  ""  — unlabeled (excluded from all stats)

Frames with YOLO detections  → typically labeled tp or fp.
Frames with VPU-only detections (YOLO silent) → typically labeled fn or tn.
All four buttons are always visible; human decides what applies.

Detail mode (D key) lets you label individual YOLO bounding boxes (tp/fp)
for frames with mixed detections.  FN/TN only apply at frame level.

Smart multi-level scheduling is preserved — the scheduler treats tp, fp, fn
as interesting hits to cluster around; tn frames are not exploited.

Charts written to <eval-dir>/stats/:
  01_confusion_matrix.png      2×2 heatmap with counts + percentages
  02_overall_metrics.png       Precision / Recall / F1 / Accuracy / Specificity
  03_frame_distribution.png    TP / FP / FN / TN frame counts
  04_counts_by_class.png       TP vs FP detection counts per YOLO class
  05_precision_by_class.png    Precision per YOLO class + overall line
  06_confidence_dist.png       TP vs FP confidence score histograms
  07_summary_table.png         All key numbers as a slide-ready table

Usage:
  python scripts/benchmark_bag.py --eval-dir data/tmp0415/eval_065
  python scripts/benchmark_bag.py --eval-dir data/tmp0415/eval_065 --stats-only

Dependencies:  pip install opencv-python numpy matplotlib
"""

import argparse
import csv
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

# All four labels
VALID_LABELS = {"tp", "fp", "fn", "tn"}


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
    out = []
    for row in rows:
        if int(row["frame_idx"]) == frame_idx:
            if source is None or row.get("source") == source:
                out.append(row)
    return out


def get_frame_label(rows, frame_idx):
    """Frame-level label: prefer YOLO row, fall back to any row."""
    for row in rows:
        if int(row["frame_idx"]) == frame_idx and row.get("source") == "yolo":
            lbl = row.get("label", "").strip()
            if lbl:
                return lbl
    for row in rows:
        if int(row["frame_idx"]) == frame_idx:
            lbl = row.get("label", "").strip()
            if lbl:
                return lbl
    return ""


def set_frame_label(rows, frame_idx, label):
    """Apply label to every row (YOLO + VPU) for this frame."""
    for row in rows:
        if int(row["frame_idx"]) == frame_idx:
            row["label"] = label


def set_row_label(row, label):
    row["label"] = label


# ── Smart frame scheduler ─────────────────────────────────────────────────────

class FrameScheduler:
    """Coarse-to-fine scheduler.  tp/fp/fn are treated as interesting hits;
    tn (and unlabeled) are not exploited around."""

    def __init__(self, frame_indices: list, labeled: dict):
        self.frames = frame_indices
        self.N = len(frame_indices)
        self.idx_set = set(frame_indices)
        self.pos_of = {f: i for i, f in enumerate(frame_indices)}

        self.labeled = dict(labeled)
        self.hits = sorted(
            [f for f, l in self.labeled.items() if l in ("tp", "fp", "fn")],
            key=lambda f: self.pos_of.get(f, 0),
        )

        self.big_step = max(1, self.N // 20)
        self.med_step = max(1, self.N // 60)
        self.exploit_radius = 5

        self._coarse_offset = 0
        self._coarse_cursor = 0
        self._explore_cursor = 0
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
        self.labeled[frame_idx] = label
        if label in ("tp", "fp", "fn") and frame_idx not in self.hits:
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


# Label → button color (BGR)
_LABEL_COLOR = {
    "tp": (0, 160, 0),    # green
    "fp": (0, 0, 200),    # red
    "fn": (0, 120, 220),  # orange
    "tn": (100, 100, 100),# gray
    "exit": (120, 90, 0), # dark amber
}


def draw_buttons(canvas_w, current_label, detail_mode=False):
    bar = np.zeros((BTN_H, canvas_w, 3), dtype=np.uint8)
    if detail_mode:
        buttons = [
            ("T: TP", "tp"),
            ("F: FP", "fp"),
            ("D: Exit detail", "exit"),
        ]
    else:
        buttons = [
            ("T: True Pos (tp)", "tp"),
            ("F: False Pos (fp)", "fp"),
            ("N: False Neg (fn)", "fn"),
            ("P: True Neg (tn)", "tn"),
        ]
    btn_w = canvas_w // len(buttons)
    for i, (text, val) in enumerate(buttons):
        base = _LABEL_COLOR.get(val, (80, 80, 80))
        x1 = i * btn_w
        x2 = x1 + btn_w - 2
        active = (current_label == val)
        color = tuple(min(255, c + 70) for c in base) if active else base
        cv2.rectangle(bar, (x1, 0), (x2, BTN_H - 1), color, -1)
        text_color = (255, 255, 255) if active else (210, 210, 210)
        tw = cv2.getTextSize(text, FONT, 0.42, 1)[0][0]
        tx = x1 + (btn_w - tw) // 2
        cv2.putText(bar, text, (tx, BTN_H - 15), FONT, 0.42, text_color, 1)
    return bar


def draw_detail_bbox(raw_img, det_row, det_cursor, det_total, max_w, max_h):
    vis = raw_img.copy()
    x1 = int(float(det_row["x1"]))
    y1 = int(float(det_row["y1"]))
    x2 = int(float(det_row["x2"]))
    y2 = int(float(det_row["y2"]))
    lbl = det_row.get("label", "").strip()
    cls = det_row.get("class_name", "?")
    conf = det_row.get("confidence", "?")
    cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 255, 255), 2)
    tag = f"[{det_cursor+1}/{det_total}] {cls} {conf}"
    if lbl:
        tag += f" ({lbl})"
    cv2.putText(vis, tag, (x1, max(12, y1 - 4)), FONT, 0.38, (0, 255, 255), 1)
    title = f"DETAIL {det_cursor+1}/{det_total}  |  T=TP  F=FP  D=exit"
    return make_panel(vis, title, max_w, max_h)


def _label_color_bgr(label):
    return _LABEL_COLOR.get(label, (80, 80, 80))


def render_frame(vpu_img, yolo_img, frame_idx, scheduler, current_label):
    left = make_panel(vpu_img, "VPU (on-device)", PANEL_MAX_W, PANEL_MAX_H)
    right = make_panel(yolo_img, "YOLO (host .pt)", PANEL_MAX_W, PANEL_MAX_H)
    sep = np.zeros((left.shape[0], GAP, 3), dtype=np.uint8)
    body = np.hstack([left, sep, right])
    canvas_w = body.shape[1]

    n_tp = sum(1 for l in scheduler.labeled.values() if l == "tp")
    n_fp = sum(1 for l in scheduler.labeled.values() if l == "fp")
    n_fn = sum(1 for l in scheduler.labeled.values() if l == "fn")
    n_tn = sum(1 for l in scheduler.labeled.values() if l == "tn")
    n_done = n_tp + n_fp + n_fn + n_tn

    status_h = 28
    status = np.zeros((status_h, canvas_w, 3), dtype=np.uint8)
    label_str = f"[{current_label}]" if current_label else "[--]"
    # Tint the label string in status bar
    lbl_color = _label_color_bgr(current_label) if current_label else (160, 160, 160)
    info_left = f"Frame {frame_idx}  "
    info_right = (f"  |  L{scheduler._level} hits:{len(scheduler.hits)} "
                  f"done:{n_done}/{scheduler.N} "
                  f"(tp:{n_tp} fp:{n_fp} fn:{n_fn} tn:{n_tn})  |  "
                  f"T=TP  F=FP  N=FN  P=TN  D=detail  B=back  Q=quit")
    tw_left = cv2.getTextSize(info_left, FONT, 0.33, 1)[0][0]
    cv2.putText(status, info_left, (8, status_h - 8), FONT, 0.33, (180, 180, 180), 1)
    cv2.putText(status, label_str, (8 + tw_left, status_h - 8), FONT, 0.33, lbl_color, 1)
    tw_lbl = cv2.getTextSize(label_str, FONT, 0.33, 1)[0][0]
    cv2.putText(status, info_right, (8 + tw_left + tw_lbl, status_h - 8),
                FONT, 0.33, (180, 180, 180), 1)

    buttons = draw_buttons(canvas_w, current_label)
    return np.vstack([status, body, buttons])


def render_detail(raw_img, det_row, det_cursor, det_total, frame_idx, scheduler):
    detail_panel = draw_detail_bbox(raw_img, det_row, det_cursor, det_total,
                                    PANEL_MAX_W * 2 + GAP, PANEL_MAX_H)
    canvas_w = detail_panel.shape[1]

    n_done = sum(1 for l in scheduler.labeled.values() if l in VALID_LABELS)
    cls = det_row.get("class_name", "?")
    conf = det_row.get("confidence", "?")
    lbl = det_row.get("label", "").strip() or "--"

    status_h = 28
    status = np.zeros((status_h, canvas_w, 3), dtype=np.uint8)
    info = (f"DETAIL  Frame {frame_idx}  det {det_cursor+1}/{det_total}  "
            f"{cls} conf:{conf} [{lbl}]  |  done:{n_done}/{scheduler.N}")
    cv2.putText(status, info, (8, status_h - 8), FONT, 0.33, (180, 180, 180), 1)

    buttons = draw_buttons(canvas_w, det_row.get("label", "").strip(), detail_mode=True)
    return np.vstack([status, detail_panel, buttons])


# ── Annotation loop ───────────────────────────────────────────────────────────

def run_annotation(eval_dir):
    csv_path = eval_dir / "detections.csv"
    raw_dir = eval_dir / "raw"
    bbox_vpu_dir = eval_dir / "bbox_vpu"
    bbox_yolo_dir = eval_dir / "bbox_yolo"

    rows = load_csv(csv_path)
    fieldnames = list(rows[0].keys()) if rows else []
    frame_indices = get_frame_indices(rows)

    if not frame_indices:
        print("No frames found in CSV.")
        return

    # Reconstruct labeled state; treat legacy "ps" as "fp"
    labeled = {}
    for fidx in frame_indices:
        lbl = get_frame_label(rows, fidx)
        if lbl == "ps":
            lbl = "fp"
        if lbl in VALID_LABELS:
            labeled[fidx] = lbl

    scheduler = FrameScheduler(frame_indices, labeled)
    frame_idx = scheduler.next_frame()
    if frame_idx is None:
        print("All frames already annotated.")
        return

    win_name = "Benchmark Annotation"
    cv2.namedWindow(win_name, cv2.WINDOW_AUTOSIZE)

    n_already = len(labeled)
    print(f"Loaded {scheduler.N} frames ({n_already} already annotated).")
    print(f"Level {scheduler._level}  big_step={scheduler.big_step}  med_step={scheduler.med_step}")
    print("Keys: T=TP  F=FP  N=FN  P=TN  D=Detail  B=Back  Q=Quit")
    print()

    unsaved = 0

    while frame_idx is not None:
        fname = f"frame_{frame_idx:05d}.png"
        vpu_img = cv2.imread(str(bbox_vpu_dir / fname))
        yolo_img = cv2.imread(str(bbox_yolo_dir / fname))
        raw_img = cv2.imread(str(raw_dir / fname)) if raw_dir.exists() else None

        if vpu_img is None:
            vpu_img = np.zeros((240, 320, 3), dtype=np.uint8)
            cv2.putText(vpu_img, "VPU: missing", (10, 120), FONT, 0.4, (100, 100, 100), 1)
        if yolo_img is None:
            yolo_img = np.zeros((240, 320, 3), dtype=np.uint8)
            cv2.putText(yolo_img, "YOLO: missing", (10, 120), FONT, 0.4, (100, 100, 100), 1)

        current_label = get_frame_label(rows, frame_idx)
        canvas = render_frame(vpu_img, yolo_img, frame_idx, scheduler, current_label)
        cv2.imshow(win_name, canvas)
        key = cv2.waitKey(0) & 0xFF

        # ── Frame-level labels ──────────────────────────────────────────────
        if key == ord("t"):
            _apply_frame_label(rows, frame_idx, "tp", scheduler)
            unsaved += 1
            frame_idx = scheduler.next_frame()

        elif key == ord("f"):
            _apply_frame_label(rows, frame_idx, "fp", scheduler)
            unsaved += 1
            frame_idx = scheduler.next_frame()

        elif key == ord("n"):
            _apply_frame_label(rows, frame_idx, "fn", scheduler)
            unsaved += 1
            frame_idx = scheduler.next_frame()

        elif key == ord("p") or key == 32:  # P or Space → TN
            _apply_frame_label(rows, frame_idx, "tn", scheduler)
            unsaved += 1
            frame_idx = scheduler.next_frame()

        elif key == ord("b") or key == 8:   # B or Backspace → go back
            if scheduler.history:
                frame_idx = scheduler.history.pop()

        elif key == ord("d"):
            # ── Detail mode: per-detection labeling (YOLO rows only) ────────
            yolo_rows = get_frame_rows(rows, frame_idx, source="yolo")
            if not yolo_rows or raw_img is None:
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
                    unsaved += 1
                    det_cursor += 1
                elif dkey == ord("f"):
                    set_row_label(det_row, "fp")
                    unsaved += 1
                    det_cursor += 1
                elif dkey == ord("p") or dkey == 32:
                    det_cursor += 1  # skip this detection
                elif dkey == ord("d") or dkey == 27:
                    in_detail = False
                elif dkey == ord("b") or dkey == 8:
                    det_cursor = max(0, det_cursor - 1)
                elif dkey == ord("q"):
                    in_detail = False
                    save_csv(csv_path, rows, fieldnames)
                    cv2.destroyAllWindows()
                    return

            # Derive frame-level hit for scheduler from per-detection labels
            det_labels = [r.get("label", "").strip() for r in yolo_rows]
            if any(l == "tp" for l in det_labels):
                scheduler.record_label(frame_idx, "tp")
            elif any(l == "fp" for l in det_labels):
                scheduler.record_label(frame_idx, "fp")
            scheduler.history.append(frame_idx)
            unsaved += 1
            frame_idx = scheduler.next_frame()

        elif key == ord("q") or key == 27:
            break

        if unsaved >= 20:
            save_csv(csv_path, rows, fieldnames)
            unsaved = 0

    save_csv(csv_path, rows, fieldnames)
    cv2.destroyAllWindows()

    yolo_rows = [r for r in rows if r.get("source") == "yolo"]
    c = {l: sum(1 for r in yolo_rows if r.get("label", "").strip() == l) for l in VALID_LABELS}
    print(f"\nYOLO rows — tp:{c['tp']}  fp:{c['fp']}  fn:{c['fn']}  tn:{c['tn']}"
          f"  unlabeled:{sum(1 for r in yolo_rows if not r.get('label','').strip())}")


def _apply_frame_label(rows, frame_idx, label, scheduler):
    set_frame_label(rows, frame_idx, label)
    scheduler.history.append(frame_idx)
    scheduler.record_label(frame_idx, label)


# ── Statistics ────────────────────────────────────────────────────────────────

def _compute_stats(rows):
    """All stats derived from the annotated CSV.

    Frame-level confusion matrix uses the frame label (YOLO row preferred).
    Per-class breakdown uses individual YOLO detection rows.
    Legacy 'ps' labels are treated as 'fp'.
    """
    frame_indices = list(OrderedDict.fromkeys(int(r["frame_idx"]) for r in rows))

    # ── Frame-level counts ────────────────────────────────────────────────────
    frame_labels = {}
    for fidx in frame_indices:
        lbl = get_frame_label(rows, fidx)
        if lbl == "ps":
            lbl = "fp"
        frame_labels[fidx] = lbl

    n_tp = sum(1 for l in frame_labels.values() if l == "tp")
    n_fp = sum(1 for l in frame_labels.values() if l == "fp")
    n_fn = sum(1 for l in frame_labels.values() if l == "fn")
    n_tn = sum(1 for l in frame_labels.values() if l == "tn")
    n_unlabeled = sum(1 for l in frame_labels.values() if l not in VALID_LABELS)
    n_labeled = n_tp + n_fp + n_fn + n_tn

    # ── Core metrics ──────────────────────────────────────────────────────────
    precision   = n_tp / (n_tp + n_fp)   if (n_tp + n_fp)   > 0 else None
    recall      = n_tp / (n_tp + n_fn)   if (n_tp + n_fn)   > 0 else None
    specificity = n_tn / (n_tn + n_fp)   if (n_tn + n_fp)   > 0 else None
    accuracy    = (n_tp + n_tn) / n_labeled if n_labeled > 0 else None
    f1 = (2 * precision * recall / (precision + recall)
          if precision is not None and recall is not None
          and (precision + recall) > 0 else None)
    fpr = 1 - specificity if specificity is not None else None
    fnr = 1 - recall      if recall      is not None else None

    # ── Per-class YOLO detection stats ───────────────────────────────────────
    # Use individual YOLO rows; legacy "ps" rows → "fp"
    yolo_rows = [r for r in rows if r.get("source") == "yolo"]
    for r in yolo_rows:
        if r.get("label", "").strip() == "ps":
            r["label"] = "fp"

    det_tp_rows = [r for r in yolo_rows if r.get("label", "").strip() == "tp"]
    det_fp_rows = [r for r in yolo_rows if r.get("label", "").strip() == "fp"]

    classes = sorted(set(r["class_name"] for r in det_tp_rows + det_fp_rows))
    per_class = {}
    for cls in classes:
        cls_tp = sum(1 for r in det_tp_rows if r["class_name"] == cls)
        cls_fp = sum(1 for r in det_fp_rows if r["class_name"] == cls)
        total = cls_tp + cls_fp
        per_class[cls] = {
            "tp": cls_tp,
            "fp": cls_fp,
            "total": total,
            "precision": cls_tp / total if total > 0 else None,
        }

    return {
        # Frame-level
        "n_frames": len(frame_indices),
        "n_labeled": n_labeled,
        "n_unlabeled": n_unlabeled,
        "tp": n_tp, "fp": n_fp, "fn": n_fn, "tn": n_tn,
        # Metrics
        "precision":   precision,
        "recall":      recall,
        "specificity": specificity,
        "accuracy":    accuracy,
        "f1":          f1,
        "fpr":         fpr,
        "fnr":         fnr,
        # Detection-level
        "det_tp_rows": det_tp_rows,
        "det_fp_rows": det_fp_rows,
        "per_class":   per_class,
        "total_yolo_dets": len(yolo_rows),
    }


def _fmt(v, pct=True):
    if v is None:
        return "n/a"
    return f"{v*100:.1f}%" if pct else f"{v:.4f}"


def _print_stats(s):
    print("\n" + "=" * 64)
    print("  YOLO BENCHMARK — FULL CONFUSION MATRIX")
    print("=" * 64)
    print(f"  Total frames in eval set   : {s['n_frames']}")
    print(f"  Frames annotated           : {s['n_labeled']}")
    print(f"  Frames unlabeled (skipped) : {s['n_unlabeled']}")
    print()
    print(f"  Confusion matrix (frame level):")
    print(f"    True  Positives  (TP)    : {s['tp']}")
    print(f"    False Positives  (FP)    : {s['fp']}")
    print(f"    False Negatives  (FN)    : {s['fn']}")
    print(f"    True  Negatives  (TN)    : {s['tn']}")
    print()
    print(f"  Precision   = TP/(TP+FP)   : {_fmt(s['precision'])}")
    print(f"  Recall      = TP/(TP+FN)   : {_fmt(s['recall'])}")
    print(f"  F1 score                   : {_fmt(s['f1'])}")
    print(f"  Accuracy    = (TP+TN)/all  : {_fmt(s['accuracy'])}")
    print(f"  Specificity = TN/(TN+FP)   : {_fmt(s['specificity'])}")
    print(f"  FPR         = FP/(FP+TN)   : {_fmt(s['fpr'])}")
    print(f"  FNR         = FN/(FN+TP)   : {_fmt(s['fnr'])}")
    if s["per_class"]:
        print()
        print(f"  YOLO detection-level (TP/FP per class):")
        print(f"  {'Class':<16}  {'TP':>5}  {'FP':>5}  {'Total':>6}  {'Precision':>9}")
        print(f"  {'-'*16}  {'-'*5}  {'-'*5}  {'-'*6}  {'-'*9}")
        for cls, cs in s["per_class"].items():
            prec = _fmt(cs["precision"]) if cs["precision"] is not None else "n/a"
            print(f"  {cls:<16}  {cs['tp']:>5}  {cs['fp']:>5}  {cs['total']:>6}  {prec:>9}")
    print("=" * 64 + "\n")


# ── Chart generation ──────────────────────────────────────────────────────────

def generate_stats(eval_dir):
    rows = load_csv(eval_dir / "detections.csv")
    s = _compute_stats(rows)
    _print_stats(s)

    if s["n_labeled"] == 0:
        print("No labeled frames — skipping chart generation.")
        return

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        import matplotlib.patches as mpatches
        from matplotlib.colors import LinearSegmentedColormap
    except ImportError:
        print("matplotlib not installed; skipping charts.  pip install matplotlib")
        return

    stats_dir = eval_dir / "stats"
    stats_dir.mkdir(exist_ok=True)

    # Shared palette
    C = {"tp": "#2ecc71", "fp": "#e74c3c", "fn": "#e67e22", "tn": "#3498db"}

    # ── 01 Confusion matrix heatmap ───────────────────────────────────────────
    cm = np.array([[s["tp"], s["fn"]],
                   [s["fp"], s["tn"]]], dtype=float)
    cm_norm = cm / cm.sum() if cm.sum() > 0 else cm

    fig, ax = plt.subplots(figsize=(5, 4.5))
    cmap = LinearSegmentedColormap.from_list("cm", ["#ffffff", "#2980b9"])
    im = ax.imshow(cm_norm, cmap=cmap, vmin=0, vmax=cm_norm.max() or 1)
    ax.set_xticks([0, 1])
    ax.set_yticks([0, 1])
    ax.set_xticklabels(["Actual: Trash", "Actual: No Trash"], fontsize=10)
    ax.set_yticklabels(["YOLO: Detected", "YOLO: Silent"], fontsize=10)
    ax.set_title("Confusion Matrix (frame level)", fontsize=12, fontweight="bold")
    labels_cm = [["TP", "FN"], ["FP", "TN"]]
    for i in range(2):
        for j in range(2):
            count = int(cm[i, j])
            pct = cm_norm[i, j] * 100
            txt_color = "white" if cm_norm[i, j] > 0.4 else "black"
            ax.text(j, i, f"{labels_cm[i][j]}\n{count}\n({pct:.1f}%)",
                    ha="center", va="center", fontsize=13,
                    color=txt_color, fontweight="bold")
    plt.colorbar(im, ax=ax, fraction=0.046, pad=0.04).set_label("Proportion")
    plt.tight_layout()
    _save_fig(fig, stats_dir / "01_confusion_matrix.png")

    # ── 02 Overall metrics bar ────────────────────────────────────────────────
    metric_names = ["Precision", "Recall", "F1 Score", "Accuracy", "Specificity", "FPR", "FNR"]
    metric_vals  = [s["precision"], s["recall"], s["f1"],
                    s["accuracy"], s["specificity"], s["fpr"], s["fnr"]]
    # Filter out None
    valid_metrics = [(n, v) for n, v in zip(metric_names, metric_vals) if v is not None]
    if valid_metrics:
        names, vals = zip(*valid_metrics)
        bar_colors = ["#e74c3c" if n in ("FPR", "FNR") else "#2980b9" for n in names]
        fig, ax = plt.subplots(figsize=(9, 4))
        bars = ax.bar(names, [v * 100 for v in vals], color=bar_colors, zorder=3)
        for bar, v in zip(bars, vals):
            ax.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 0.8,
                    f"{v*100:.1f}%", ha="center", va="bottom", fontsize=10, fontweight="bold")
        ax.set_ylim(0, 115)
        ax.set_ylabel("Value (%)")
        ax.set_title("Overall Performance Metrics", fontsize=12, fontweight="bold")
        ax.grid(axis="y", alpha=0.3, zorder=0)
        plt.tight_layout()
        _save_fig(fig, stats_dir / "02_overall_metrics.png")

    # ── 03 Frame distribution ─────────────────────────────────────────────────
    dist_labels = ["TP", "FP", "FN", "TN"]
    dist_vals   = [s["tp"], s["fp"], s["fn"], s["tn"]]
    dist_colors = [C["tp"], C["fp"], C["fn"], C["tn"]]
    non_zero = [(l, v, c) for l, v, c in zip(dist_labels, dist_vals, dist_colors) if v > 0]
    if non_zero:
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10, 4.5))
        # Bar chart
        lbls, vals, cols = zip(*non_zero)
        bars = ax1.bar(lbls, vals, color=cols, zorder=3)
        for bar, v in zip(bars, vals):
            ax1.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 0.3,
                     str(int(v)), ha="center", va="bottom", fontsize=11, fontweight="bold")
        ax1.set_ylabel("Frame count")
        ax1.set_title("Frame Label Distribution")
        ax1.grid(axis="y", alpha=0.3, zorder=0)
        # Pie chart
        all_lbl = ["TP", "FP", "FN", "TN"]
        all_val = [s["tp"], s["fp"], s["fn"], s["tn"]]
        all_col = [C["tp"], C["fp"], C["fn"], C["tn"]]
        pie_v = [v for v in all_val if v > 0]
        pie_l = [f"{l}\n{v}" for l, v in zip(all_lbl, all_val) if v > 0]
        pie_c = [c for c, v in zip(all_col, all_val) if v > 0]
        ax2.pie(pie_v, labels=pie_l, colors=pie_c, autopct="%1.1f%%",
                startangle=90, textprops={"fontsize": 10})
        ax2.set_title("Proportion of Frame Labels")
        plt.suptitle("Frame-Level Confusion Matrix Distribution", fontsize=12, fontweight="bold")
        plt.tight_layout()
        _save_fig(fig, stats_dir / "03_frame_distribution.png")

    # ── 04 TP/FP counts per class ─────────────────────────────────────────────
    classes = list(s["per_class"].keys())
    if classes:
        tp_counts = [s["per_class"][c]["tp"] for c in classes]
        fp_counts = [s["per_class"][c]["fp"] for c in classes]
        fig_w = max(6, len(classes) * 1.2 + 2)

        fig, ax = plt.subplots(figsize=(fig_w, 5))
        x = np.arange(len(classes))
        w = 0.38
        b_tp = ax.bar(x - w / 2, tp_counts, w, color=C["tp"], label="True Positive (TP)")
        b_fp = ax.bar(x + w / 2, fp_counts, w, color=C["fp"], label="False Positive (FP)")
        for bar in list(b_tp) + list(b_fp):
            h = bar.get_height()
            if h > 0:
                ax.text(bar.get_x() + bar.get_width() / 2, h + 0.2, str(int(h)),
                        ha="center", va="bottom", fontsize=8)
        ax.set_xticks(x)
        ax.set_xticklabels(classes, rotation=20, ha="right")
        ax.set_ylabel("Detection count")
        ax.set_title("YOLO Detection TP vs FP per Class", fontsize=12, fontweight="bold")
        ax.legend()
        ax.grid(axis="y", alpha=0.3)
        plt.tight_layout()
        _save_fig(fig, stats_dir / "04_counts_by_class.png")

        # ── 05 Precision per class ────────────────────────────────────────────
        precisions = [s["per_class"][c]["precision"] for c in classes]
        has_prec = [p is not None for p in precisions]
        if any(has_prec):
            fig, ax = plt.subplots(figsize=(fig_w, 5))
            bar_colors = []
            bar_vals = []
            for p in precisions:
                if p is None:
                    bar_colors.append("#cccccc")
                    bar_vals.append(0)
                elif p >= 0.8:
                    bar_colors.append("#27ae60")
                    bar_vals.append(p * 100)
                elif p >= 0.5:
                    bar_colors.append("#f39c12")
                    bar_vals.append(p * 100)
                else:
                    bar_colors.append("#e74c3c")
                    bar_vals.append(p * 100)
            bars = ax.bar(classes, bar_vals, color=bar_colors, zorder=3)
            if s["precision"] is not None:
                ax.axhline(s["precision"] * 100, color="#2980b9", linestyle="--",
                           linewidth=1.5, label=f"Overall {s['precision']*100:.1f}%", zorder=4)
                ax.legend(fontsize=10)
            for bar, p in zip(bars, precisions):
                if p is not None:
                    ax.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 1.5,
                            f"{p*100:.0f}%", ha="center", va="bottom",
                            fontsize=9, fontweight="bold")
            ax.set_ylim(0, 115)
            ax.set_ylabel("Precision (%)")
            ax.set_title("YOLO Precision by Class", fontsize=12, fontweight="bold")
            ax.grid(axis="y", alpha=0.3, zorder=0)
            plt.xticks(rotation=20, ha="right")
            plt.tight_layout()
            _save_fig(fig, stats_dir / "05_precision_by_class.png")

    # ── 06 Confidence distribution ────────────────────────────────────────────
    tp_confs = _safe_floats(s["det_tp_rows"], "confidence")
    fp_confs = _safe_floats(s["det_fp_rows"], "confidence")
    if tp_confs or fp_confs:
        fig, axes = plt.subplots(1, 2, figsize=(12, 5))

        bins = np.linspace(0, 1, 21)
        ax = axes[0]
        if tp_confs:
            ax.hist(tp_confs, bins=bins, color=C["tp"], alpha=0.75,
                    label=f"TP  (n={len(tp_confs)})")
        if fp_confs:
            ax.hist(fp_confs, bins=bins, color=C["fp"], alpha=0.75,
                    label=f"FP  (n={len(fp_confs)})")
        ax.set_xlabel("Confidence score")
        ax.set_ylabel("Count")
        ax.set_title("Confidence Distribution: TP vs FP")
        ax.legend()
        ax.grid(alpha=0.3)

        # CDF view
        ax2 = axes[1]
        for confs, color, label in [(tp_confs, C["tp"], "TP"), (fp_confs, C["fp"], "FP")]:
            if confs:
                sorted_c = np.sort(confs)
                cdf = np.arange(1, len(sorted_c) + 1) / len(sorted_c)
                ax2.plot(sorted_c, cdf, color=color, linewidth=2, label=f"{label} (n={len(confs)})")
        ax2.set_xlabel("Confidence score")
        ax2.set_ylabel("Cumulative fraction")
        ax2.set_title("Confidence CDF: TP vs FP")
        ax2.legend()
        ax2.grid(alpha=0.3)

        plt.suptitle("YOLO Detection Confidence Analysis", fontsize=12, fontweight="bold")
        plt.tight_layout()
        _save_fig(fig, stats_dir / "06_confidence_dist.png")

    # ── 07 Summary table ──────────────────────────────────────────────────────
    tbl_rows = [
        ["Metric", "Value"],
        ["Total frames in eval", str(s["n_frames"])],
        ["Frames annotated", str(s["n_labeled"])],
        ["", ""],
        ["True  Positives (TP)", str(s["tp"])],
        ["False Positives (FP)", str(s["fp"])],
        ["False Negatives (FN)", str(s["fn"])],
        ["True  Negatives (TN)", str(s["tn"])],
        ["", ""],
        ["Precision  TP/(TP+FP)", _fmt(s["precision"])],
        ["Recall     TP/(TP+FN)", _fmt(s["recall"])],
        ["F1 Score", _fmt(s["f1"])],
        ["Accuracy   (TP+TN)/N", _fmt(s["accuracy"])],
        ["Specificity TN/(TN+FP)", _fmt(s["specificity"])],
        ["FPR  FP/(FP+TN)", _fmt(s["fpr"])],
        ["FNR  FN/(FN+TP)", _fmt(s["fnr"])],
    ]
    if classes:
        tbl_rows += [["", ""], ["Class (detection)", "TP / FP / Precision"]]
        for cls, cs in s["per_class"].items():
            prec_str = _fmt(cs["precision"]) if cs["precision"] is not None else "n/a"
            tbl_rows.append([f"  {cls}", f"{cs['tp']} / {cs['fp']} / {prec_str}"])

    n_rows = len(tbl_rows)
    fig_h = max(5, n_rows * 0.38 + 1)
    fig, ax = plt.subplots(figsize=(8, fig_h))
    ax.axis("off")
    tbl = ax.table(cellText=tbl_rows, loc="center", cellLoc="left")
    tbl.auto_set_font_size(False)
    tbl.set_fontsize(10)
    tbl.scale(1.2, 1.5)
    # Header row
    for j in range(2):
        tbl[0, j].set_facecolor("#2c3e50")
        tbl[0, j].set_text_props(color="white", fontweight="bold")
    # Highlight TP/FP/FN/TN rows
    highlight = {"True  Positives (TP)": "#d5f5e3",
                 "False Positives (FP)": "#fadbd8",
                 "False Negatives (FN)": "#fdebd0",
                 "True  Negatives (TN)": "#d6eaf8"}
    for i, row_data in enumerate(tbl_rows):
        if row_data[0] in highlight:
            for j in range(2):
                tbl[i, j].set_facecolor(highlight[row_data[0]])

    plt.title("YOLO Model Benchmark Summary", pad=14, fontsize=13, fontweight="bold")
    plt.tight_layout()
    _save_fig(fig, stats_dir / "07_summary_table.png", bbox_inches="tight")

    print(f"\nAll charts saved to {stats_dir}/")


def _safe_floats(rows, key):
    out = []
    for r in rows:
        try:
            out.append(float(r[key]))
        except (ValueError, KeyError):
            pass
    return out


def _save_fig(fig, path, **kwargs):
    import matplotlib.pyplot as plt
    fig.savefig(str(path), dpi=150, **kwargs)
    plt.close(fig)
    print(f"  {path.name}")


# ── Main ──────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(
        description="Annotate TP/FP/FN/TN and generate full confusion-matrix benchmarks.",
    )
    parser.add_argument("--eval-dir", required=True,
                        help="Eval output directory (from eval_bag_detections.py)")
    parser.add_argument("--stats-only", action="store_true",
                        help="Skip annotation GUI; regenerate stats/charts only")
    args = parser.parse_args()

    eval_dir = Path(args.eval_dir)
    for p in [eval_dir / "detections.csv", eval_dir / "bbox_vpu", eval_dir / "bbox_yolo"]:
        if not p.exists():
            print(f"Missing: {p}", file=sys.stderr)
            sys.exit(1)

    if not args.stats_only:
        run_annotation(eval_dir)

    generate_stats(eval_dir)


if __name__ == "__main__":
    main()
