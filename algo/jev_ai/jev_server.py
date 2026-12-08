#!/usr/bin/env python3
"""
MTC UGV — Yerel Tiny-Jev (/v1/systemone) HTTP Sunucusu

lostargon/Tiny-Jev modelini GPU (CUDA) veya CPU üzerine yükler ve
TypeSafe / Ollama uyumlu POST /v1/systemone uç noktasını sunar.

Kullanım:
    python3 algo/jev_ai/jev_server.py --port 8090
"""

import argparse
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import torch
from transformers import AutoModel, AutoTokenizer


class TinyJevEngine:
    def __init__(self, model_id: str, device: str, noul_threshold: float = 0.72) -> None:
        self.model_id = model_id
        self.noul_threshold = noul_threshold
        self.lock = threading.Lock()

        if device == "auto":
            self.device = "cuda" if torch.cuda.is_available() else "cpu"
        else:
            self.device = device

        dtype = torch.float16 if self.device == "cuda" else torch.float32
        t0 = time.monotonic()
        print(f"[JEV SERVER] Model yukleniyor: {model_id} ({self.device}, {dtype})...", flush=True)
        self.tokenizer = AutoTokenizer.from_pretrained(model_id, trust_remote_code=True)
        self.model = (
            AutoModel.from_pretrained(model_id, trust_remote_code=True, dtype=dtype)
            .eval()
            .to(self.device)
        )

        # CUDA warmup (ilk isteğin gecikmesini azaltır)
        with torch.no_grad():
            self.model.choice(self.tokenizer, {"warmup": True}, "Warmup?", ["ok", "skip"])

        vram_mb = (
            round(torch.cuda.memory_allocated() / (1024**2), 1)
            if self.device == "cuda"
            else 0.0
        )
        print(
            f"[JEV SERVER] Hazir ({time.monotonic() - t0:.2f}s) | Cihaz: {self.device} | VRAM: {vram_mb} MB",
            flush=True,
        )

    def vram_mb(self) -> float:
        if self.device == "cuda":
            return round(torch.cuda.memory_allocated() / (1024**2), 1)
        return 0.0

    def evaluate(self, state, questions: dict) -> dict:
        t0 = time.monotonic()
        results = {}

        with self.lock, torch.no_grad():
            for q_name, q_spec in questions.items():
                q_type = str(q_spec.get("type", "choice")).lower()
                instructions = str(q_spec.get("instructions", q_name))
                criteria = q_spec.get("criteria")

                if q_type == "choice":
                    if isinstance(criteria, dict):
                        options = list(criteria.keys())
                        # Kriter açıklamalarını talimata ekle
                        desc = "; ".join(f"{k}: {v}" for k, v in criteria.items())
                        prompt = f"{instructions} ({desc})"
                    elif isinstance(criteria, list):
                        options = [str(x) for x in criteria]
                        prompt = instructions
                    else:
                        options = ["yes", "no"]
                        prompt = instructions

                    res = self.model.choice(self.tokenizer, state, prompt, options)
                    if isinstance(res, dict):
                        results[q_name] = res
                    else:
                        results[q_name] = {"choice": str(res)}

                elif q_type == "noul":
                    prob = float(self.model.noul(self.tokenizer, state, instructions))
                    threshold = float(q_spec.get("threshold", self.noul_threshold))
                    results[q_name] = {
                        "value": prob >= threshold,
                        "probability": round(prob, 4),
                    }

                elif q_type == "score":
                    labels = criteria if isinstance(criteria, list) else ["low", "medium", "high"]
                    res = self.model.score(self.tokenizer, state, instructions, labels)
                    results[q_name] = res if isinstance(res, dict) else {"score": float(res)}

                else:
                    results[q_name] = {"error": f"Unsupported question type: {q_type}"}

        return {
            "model": self.model_id,
            "latency_ms": round((time.monotonic() - t0) * 1000.0, 1),
            "results": results,
        }


def make_handler(engine: TinyJevEngine):
    class SystemOneHandler(BaseHTTPRequestHandler):
        def _send_json(self, code: int, payload: dict) -> None:
            raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self) -> None:
            if self.path in ("/health", "/"):
                self._send_json(
                    200,
                    {
                        "status": "ok",
                        "model": engine.model_id,
                        "device": engine.device,
                        "vram_mb": engine.vram_mb(),
                        "endpoint": "/v1/systemone",
                    },
                )
            else:
                self._send_json(404, {"error": "Not found"})

        def do_POST(self) -> None:
            if self.path != "/v1/systemone":
                self._send_json(404, {"error": "Use POST /v1/systemone"})
                return

            length = int(self.headers.get("Content-Length", "0"))
            try:
                body = self.rfile.read(length).decode("utf-8")
                data = json.loads(body) if body else {}
            except Exception as exc:
                self._send_json(400, {"error": f"Invalid JSON: {exc}"})
                return

            state = data.get("state", "")
            questions = data.get("questions", {})
            if not isinstance(questions, dict) or not questions:
                self._send_json(400, {"error": "Missing or empty 'questions' object"})
                return

            try:
                out = engine.evaluate(state, questions)
                self._send_json(200, out)
            except Exception as exc:
                self._send_json(500, {"error": str(exc)})

        def log_message(self, format: str, *args) -> None:
            # 4 Hz isteklerde terminal kirliliğini önle
            return

    return SystemOneHandler


def main() -> None:
    parser = argparse.ArgumentParser(description="Yerel Tiny-Jev /v1/systemone Sunucusu")
    parser.add_argument("--model", default="lostargon/Tiny-Jev", help="HuggingFace model ID")
    parser.add_argument("--host", default="127.0.0.1", help="Dinlenecek IP")
    parser.add_argument("--port", type=int, default=8090, help="Dinlenecek port")
    parser.add_argument("--device", default="auto", choices=["auto", "cuda", "cpu"])
    parser.add_argument("--noul-threshold", type=float, default=0.72)
    args = parser.parse_args()

    engine = TinyJevEngine(args.model, args.device, args.noul_threshold)
    server = ThreadingHTTPServer((args.host, args.port), make_handler(engine))
    print(f"[JEV SERVER] Dinleniyor: http://{args.host}:{args.port}/v1/systemone", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[JEV SERVER] Kapatiliyor...", flush=True)
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
