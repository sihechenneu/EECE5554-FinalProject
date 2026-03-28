#!/usr/bin/env python3
import http.server
import socketserver
import subprocess
import urllib.parse
import os

class SSHLogHandler(http.server.SimpleHTTPRequestHandler):
    def do_GET(self):
        parsed = urllib.parse.urlparse(self.path)
        # Serve the SSH fetch API
        if parsed.path == '/api/fetch_ssh':
            query = urllib.parse.parse_qs(parsed.query)
            host = query.get('host', [''])[0]
            user = query.get('user', [''])[0]
            path = query.get('path', [''])[0]

            if not host or not path:
                self.send_response(400)
                self.end_headers()
                self.wfile.write(b"Missing host or path")
                return

            # Using system ssh command for passwordless/key-based remote fetch
            ssh_cmd = ['ssh', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=no']
            if user:
                ssh_cmd.append(f"{user}@{host}")
            else:
                ssh_cmd.append(host)
            # Handle ~ expansion and robust quoting for the remote shell
            clean_path = path.replace('"', '\\"') # escape any double quotes
            if clean_path.startswith('~/'):
                norm_path = f'${{HOME}}/{clean_path[2:]}'
            elif clean_path == '~':
                norm_path = '${HOME}'
            else:
                norm_path = f'"{clean_path}"'

            remote_script = (
                f'if [ -d {norm_path} ]; then '
                f'find {norm_path} -maxdepth 1 -type f -name "*.log" | sort | xargs cat; '
                f'else cat {norm_path}; fi'
            )
            ssh_cmd.append(remote_script)

            try:
                result = subprocess.run(ssh_cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=15)
                if result.returncode == 0:
                    self.send_response(200)
                    self.send_header('Content-type', 'text/plain')
                    self.end_headers()
                    self.wfile.write(result.stdout.encode('utf-8'))
                else:
                    self.send_response(500)
                    self.send_header('Content-type', 'text/plain')
                    self.end_headers()
                    err_msg = f"SSH Command Failed.\nError:\n{result.stderr}\nTarget:\n{' '.join(ssh_cmd)}"
                    self.wfile.write(err_msg.encode('utf-8'))
            except Exception as e:
                self.send_response(500)
                self.send_header('Content-type', 'text/plain')
                self.end_headers()
                self.wfile.write(f"Server backend error:\n{str(e)}".encode('utf-8'))
            return

        # Suppress noisy favicon 404s
        if parsed.path == '/favicon.ico':
            self.send_response(204)
            self.end_headers()
            return

        # Serve static files (like index.html) for all other paths
        return super().do_GET()

if __name__ == '__main__':
    PORT = 8000
    os.chdir(os.path.dirname(os.path.abspath(__file__)))

    class ThreadedHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
        allow_reuse_address = True
        daemon_threads = True

    with ThreadedHTTPServer(("", PORT), SSHLogHandler) as httpd:
        print(f"Log Parser running securely on local port {PORT}")
        print(f" -> Open http://localhost:{PORT} in your web browser! <- ")
        httpd.serve_forever()
