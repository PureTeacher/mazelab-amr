"""Serve the MazeLab console from localhost and open the default browser."""
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import webbrowser

root = Path(__file__).resolve().parent / "dist"
handler = partial(SimpleHTTPRequestHandler, directory=str(root))
if __name__ == "__main__":
    with ThreadingHTTPServer(("127.0.0.1", 8740), handler) as server:
        url = "http://127.0.0.1:8740/"
        print(f"MazeLab 已启动：{url}  ·  按 Ctrl+C 退出。", flush=True)
        webbrowser.open(url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
