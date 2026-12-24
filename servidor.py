"""Consola privada de experimentos. Cada petición ejecuta la física local."""

import argparse
import json
import re
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

class Consola(BaseHTTPRequestHandler):
    def enviar(self, cuerpo, tipo="application/json", estado=200):
        if not isinstance(cuerpo, bytes):
            cuerpo = json.dumps(cuerpo, ensure_ascii=False, allow_nan=False).encode()
        total = len(cuerpo)
        rango = self.headers.get("Range", "")
        parcial = None
        if tipo == "video/mp4" and rango:
            m = re.fullmatch(r"bytes=([0-9]{1,15})-([0-9]{0,15})", rango)
            if m:
                a = int(m[1])
                b = min(total - 1, int(m[2]) if m[2] else total - 1)
                if a > b:
                    self.send_response(416)
                    self.send_header("Content-Range", f"bytes */{total}")
                    self.end_headers()
                    return
                parcial = f"bytes {a}-{b}/{total}"
                cuerpo = cuerpo[a : b + 1]
                estado = 206
        self.send_response(estado)
        if tipo == "video/mp4":
            self.send_header("Accept-Ranges", "bytes")
        if parcial:
            self.send_header("Content-Range", parcial)
        self.send_header("Content-Type", tipo)
        self.send_header("Content-Length", str(len(cuerpo)))
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        try:
            self.wfile.write(cuerpo)
        except (BrokenPipeError, ConnectionResetError):
            return

    def valido(self):
        host = self.headers.get("Host", "")
        return (
            host
            in [f"{h}:{self.server.server_port}" for h in ("localhost", "127.0.0.1")]
            and self.headers.get("Origin", f"http://{host}") == f"http://{host}"
        )

    def do_GET(self):
        if not self.valido():
            return self.send_error(403)
        ruta = urlsplit(self.path).path
        if ruta == "/":
            ruta = "/isaac"
        if ruta == "/isaac" or ruta.startswith("/isaac/"):
            from laboratorio_isaac import servir

            return servir(self, ruta)
        return self.send_error(404)

    def do_POST(self):
        if self.path == "/isaac/iniciar":
            if (
                not self.valido()
                or self.headers.get_content_type() != "application/json"
            ):
                return self.send_error(403)
            try:
                n = int(self.headers.get("Content-Length", "0"))
                if not 0 < n <= 128:
                    raise ValueError
                args = json.loads(self.rfile.read(n))
            except (TypeError, ValueError):
                return self.send_error(400)
            from laboratorio_isaac import iniciar

            datos, estado = iniciar(args)
            return self.enviar(datos, estado=estado)
        return self.send_error(404)

if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--puerto", type=int, default=8751)
    args = cli.parse_args()
    with ThreadingHTTPServer(("127.0.0.1", args.puerto), Consola) as server:
        print(f"G01 · http://127.0.0.1:{server.server_port}/", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
