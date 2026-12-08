"""Local interactive globe/denial editor. Saving never starts a simulator."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import secrets
import sys
import webbrowser

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from saarthi.simcore.gnss import GnssConfig


def make_server(port=0):
    nonce = secrets.token_urlsafe(24)
    target = ROOT / "configs/local/gnss_session.json"
    default = ROOT / "configs/sim/gnss/bennett_denial.yaml"

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, status, value, mime="application/json"):
            body = value.encode() if isinstance(value, str) else json.dumps(value).encode()
            self.send_response(status)
            self.send_header("Content-Type", mime + "; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                html = (ROOT / "src/saarthi/ue/earth_setup.html").read_text(encoding="utf-8")
                self.reply(200, html.replace("__SESSION_NONCE__", nonce), "text/html")
            elif self.path == "/config":
                source = target if target.exists() else default
                self.reply(200, yaml.safe_load(source.read_text(encoding="utf-8")))
            else:
                self.reply(404, {"error": "Not found"})

        def do_POST(self):
            if self.path != "/scenario" or self.headers.get("X-Session-Nonce") != nonce:
                self.reply(403, {"error": "Invalid session"})
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 65536:
                    raise ValueError("Scenario must be smaller than 64 KiB")
                value = json.loads(self.rfile.read(size))
                GnssConfig.from_dict(value)
                seed = value.get("seed", 1)
                if type(seed) is not int or not 0 <= seed <= 2147483647:
                    raise ValueError("seed must be an integer between 0 and 2147483647")
                # Keep only the documented fields: no tokens, URLs or commands in the scenario.
                value = {k: value[k] for k in ("schema", "origin", "receiver", "denied", "seed") if k in value}
                target.parent.mkdir(parents=True, exist_ok=True)
                temp = target.with_suffix(".tmp")
                temp.write_text(json.dumps(value, indent=2, allow_nan=False), encoding="utf-8")
                temp.replace(target)
                self.reply(200, {"saved": "configs/local/gnss_session.json"})
            except (ValueError, TypeError, KeyError, OSError) as error:
                self.reply(400, {"error": str(error)})

    return ThreadingHTTPServer(("127.0.0.1", port), Handler)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", type=int, default=0)
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args(argv)
    server = make_server(args.port)
    url = f"http://127.0.0.1:{server.server_port}"
    print(f"Earth scenario editor: {url}\nCtrl+C stops the editor. Saving does not launch a flight.", flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
