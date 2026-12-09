"""Serve the local Web Serial page on a temporary localhost port."""

from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import threading
import webbrowser


TOOL_DIRECTORY = Path(__file__).resolve().parent


class ViewerHandler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(TOOL_DIRECTORY), **kwargs)

    def log_message(self, format_string, *args):
        pass


def main():
    server = ThreadingHTTPServer(("127.0.0.1", 0), ViewerHandler)
    address, port = server.server_address
    url = f"http://{address}:{port}/visualizer.html"
    print("Opening the MPU6050 viewer. Leave this window open while using it.")
    print("Close this window to stop the local viewer.")
    threading.Timer(0.5, webbrowser.open, args=(url,)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
