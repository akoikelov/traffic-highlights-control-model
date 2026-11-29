"""Делает report.html: ту же страницу, но самостоятельную, чтобы открывать её двойным кликом.
Добавляет полный HTML-каркас с кодировкой UTF-8 и встраивает data.json и timespace.json прямо в страницу
(браузер не даёт странице, открытой как файл, загружать соседние файлы через fetch).
Анимации (GIF) остаются отдельными файлами рядом. Запуск из папки report: uv run python build_standalone.py"""
from pathlib import Path

R = Path(__file__).resolve().parent
page = (R / "index.html").read_text(encoding="utf-8")
data = (R / "data.json").read_text(encoding="utf-8")
ts = (R / "timespace.json").read_text(encoding="utf-8")
head_end = page.index("</style>") + len("</style>")
head, body = page[:head_end], page[head_end:]
inline = f"<script>window.REPORT_DATA = {data};\nwindow.REPORT_TS = {ts};</script>\n"
body = body.replace('<script src="https://cdnjs', inline + '<script src="https://cdnjs', 1)
html = ('<!doctype html>\n<html lang="ru">\n<head>\n<meta name="viewport" content="width=device-width, initial-scale=1">\n'
        + head.replace('<meta charset="utf-8">', '<meta charset="utf-8">', 1)
        + '\n</head>\n<body>' + body + '\n</body>\n</html>\n')
# Делаем файл независимым от кодировки: все не-ASCII символы заменяем на escape-последовательности.
# В HTML это &#NNNN;, внутри <script> это \\uXXXX (иначе браузер, принявший файл за Windows-1251/1252,
# покажет «кракозябры»). В <style> русские только комментарии, их убираем.
import re
def esc_html(t):
    return t.encode("ascii", "xmlcharrefreplace").decode("ascii")
def esc_js(t):
    return "".join(c if ord(c) < 128 else "\\u%04x" % ord(c) if ord(c) < 0x10000 else
                   "\\u%04x\\u%04x" % (0xD800 + ((ord(c) - 0x10000) >> 10), 0xDC00 + ((ord(c) - 0x10000) & 0x3FF)) for c in t)
parts = re.split(r"(<script[^>]*>.*?</script>|<style>.*?</style>)", html, flags=re.S)
out = []
for part in parts:
    if part.startswith("<script"):
        out.append(esc_js(part))
    elif part.startswith("<style>"):
        out.append(re.sub(r"/\*.*?\*/", "", part, flags=re.S).encode("ascii", "ignore").decode("ascii"))
    else:
        out.append(esc_html(part))
html = "".join(out)
(R / "report.html").write_text(html, encoding="ascii")
print("report.html:", round((R / "report.html").stat().st_size / 1024), "КБ")
