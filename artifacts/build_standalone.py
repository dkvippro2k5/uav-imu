"""Đóng gói mỗi trang trực quan thành một file HTML độc lập (nhúng sẵn dữ liệu), mở bằng nhấp đúp.

    python artifacts/build_standalone.py

Tạo artifacts/<trang>.html cho data_viewer, insane_viewer, compare_viewer (trang nào có dữ liệu thì tạo).
Trước đó cần chạy các lệnh xuất dữ liệu:
    python -m src.data_generator.export_viewer
    python -I artifacts/insane_viewer/export_insane.py <thư mục INSANE> artifacts/insane_viewer/data
    python -m src.data_generator.export_compare
"""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
PAGES = ["data_viewer", "insane_viewer", "compare_viewer", "common_review"]
HEAD = ('<!doctype html>\n<html lang="vi">\n<head>\n<meta charset="utf-8">\n'
        '<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">\n')


def build(name):
    src = HERE / name / "index.html"
    data_dir = HERE / name / "data"
    files = sorted(data_dir.glob("*.json")) if data_dir.exists() else []
    if not src.exists() or not files:
        return None
    data = {f"data/{p.name}": json.loads(p.read_text(encoding="utf-8")) for p in files}
    blob = json.dumps(data, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/")
    page = src.read_text(encoding="utf-8")
    out = HERE / f"{name}.html"
    out.write_text(HEAD + f"<script>window.__DATA={blob};</script>\n</head>\n<body>\n" + page + "\n</body>\n</html>\n",
                   encoding="utf-8")
    return out


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    for name in PAGES:
        out = build(name)
        if out:
            print("tạo", out, f"{out.stat().st_size / 1e6:.1f} MB")
        else:
            print("bỏ qua", name, "(chưa có trang hoặc dữ liệu)")


if __name__ == "__main__":
    main()
