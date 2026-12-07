"""极简 Markdown -> 单页 HTML 转换器（仅覆盖本实验文档用到的语法）。

用法: python tools/md2html.py 说明文档.md 说明文档.html
支持: 标题、段落、粗体、行内代码、有序/无序列表、管道表格、图片、代码块、链接。
输出为自包含 HTML（图片按相对路径引用，打印时可一并导出 PDF）。
"""
import re
import sys
import html
from pathlib import Path

CSS = """
:root { --ink:#1f2328; --muted:#57606a; --line:#d0d7de; --accent:#0b5cad; }
* { box-sizing: border-box; }
body {
  margin: 0 auto; max-width: 900px; padding: 48px 40px 80px;
  font-family: "Microsoft YaHei", "PingFang SC", "Helvetica Neue", Arial, sans-serif;
  color: var(--ink); background: #fff;
  font-size: 15.5px; line-height: 1.85;
}
h1 { font-size: 28px; margin: 0 0 6px; letter-spacing: .5px; }
h2 { font-size: 21px; margin: 42px 0 12px; padding-bottom: 6px;
     border-bottom: 2px solid var(--line); }
h3 { font-size: 17px; margin: 28px 0 8px; color: var(--accent); }
p { margin: 10px 0; text-align: justify; }
code { background: #f3f4f6; padding: 1px 5px; border-radius: 4px;
       font-family: Consolas, "Courier New", monospace; font-size: 13.5px; }
pre { background: #f6f8fa; border: 1px solid var(--line); border-radius: 8px;
      padding: 14px 16px; overflow-x: auto; line-height: 1.55; }
pre code { background: none; padding: 0; }
img { display: block; max-width: 100%; margin: 18px auto 6px;
      border: 1px solid #eaeef2; border-radius: 6px; }
figure { margin: 22px 0; }
figcaption { text-align: center; color: var(--muted); font-size: 13.5px; margin-top: 6px; }
table { border-collapse: collapse; width: 100%; margin: 16px 0; font-size: 14px; }
th, td { border: 1px solid var(--line); padding: 7px 10px; text-align: left; }
th { background: #f6f8fa; font-weight: 600; }
tr:nth-child(even) td { background: #fbfcfd; }
blockquote { margin: 14px 0; padding: 8px 16px; color: var(--muted);
             border-left: 4px solid var(--line); background: #fafbfc; }
ul, ol { padding-left: 26px; }
li { margin: 4px 0; }
hr { border: none; border-top: 1px solid var(--line); margin: 32px 0; }
.meta { color: var(--muted); font-size: 14px; margin-bottom: 28px; }
@media print {
  body { max-width: none; padding: 0 8mm; font-size: 12.5pt; }
  h2 { page-break-after: avoid; }
  img, table, pre { page-break-inside: avoid; }
}
"""


def inline(text: str) -> str:
    text = html.escape(text, quote=False)
    text = re.sub(r"`([^`]+)`", r"<code>\1</code>", text)
    text = re.sub(r"\*\*([^*]+)\*\*", r"<strong>\1</strong>", text)
    text = re.sub(r"\[([^\]]+)\]\(([^)]+)\)", r'<a href="\2">\1</a>', text)
    text = text.replace("&lt;br&gt;", "<br>")
    return text


def convert(md: str) -> str:
    lines = md.splitlines()
    out = []
    i = 0
    n = len(lines)

    while i < n:
        line = lines[i]
        s = line.strip()

        if not s:
            i += 1
            continue

        if s.startswith("```"):
            i += 1
            buf = []
            while i < n and not lines[i].strip().startswith("```"):
                buf.append(html.escape(lines[i]))
                i += 1
            i += 1
            out.append("<pre><code>" + "\n".join(buf) + "</code></pre>")
            continue

        if s.startswith("#"):
            level = len(s) - len(s.lstrip("#"))
            out.append(f"<h{level}>{inline(s[level:].strip())}</h{level}>")
            i += 1
            continue

        if s.startswith("---") and set(s) == {"-"}:
            out.append("<hr>")
            i += 1
            continue

        m = re.match(r"^!\[([^\]]*)\]\(([^)]+)\)$", s)
        if m:
            alt, src = m.group(1), m.group(2)
            out.append(f'<figure><img src="{src}" alt="{alt}">'
                       f'<figcaption>{inline(alt)}</figcaption></figure>')
            i += 1
            continue

        if s.startswith("|") and i + 1 < n and re.match(r"^\|[\s:|-]+\|$", lines[i + 1].strip()):
            header = [c.strip() for c in s.strip("|").split("|")]
            i += 2
            rows = []
            while i < n and lines[i].strip().startswith("|"):
                rows.append([c.strip() for c in lines[i].strip().strip("|").split("|")])
                i += 1
            t = ["<table><thead><tr>"]
            t += [f"<th>{inline(c)}</th>" for c in header]
            t.append("</tr></thead><tbody>")
            for r in rows:
                t.append("<tr>" + "".join(f"<td>{inline(c)}</td>" for c in r) + "</tr>")
            t.append("</tbody></table>")
            out.append("".join(t))
            continue

        if re.match(r"^[-*]\s+", s):
            items = []
            while i < n and re.match(r"^[-*]\s+", lines[i].strip()):
                items.append(inline(re.sub(r"^[-*]\s+", "", lines[i].strip())))
                i += 1
            out.append("<ul>" + "".join(f"<li>{x}</li>" for x in items) + "</ul>")
            continue

        if re.match(r"^\d+\.\s+", s):
            items = []
            while i < n and re.match(r"^\d+\.\s+", lines[i].strip()):
                items.append(inline(re.sub(r"^\d+\.\s+", "", lines[i].strip())))
                i += 1
            out.append("<ol>" + "".join(f"<li>{x}</li>" for x in items) + "</ol>")
            continue

        if s.startswith(">"):
            out.append(f"<blockquote>{inline(s.lstrip('> '))}</blockquote>")
            i += 1
            continue

        buf = [s]
        i += 1
        while i < n:
            nxt = lines[i].strip()
            if (not nxt or nxt.startswith(("#", "|", "```", ">", "!["))
                    or re.match(r"^[-*]\s+", nxt) or re.match(r"^\d+\.\s+", nxt)
                    or (nxt.startswith("---") and set(nxt) == {"-"})):
                break
            buf.append(nxt)
            i += 1
        out.append("<p>" + inline(" ".join(buf)) + "</p>")

    return "\n".join(out)


def main():
    src = Path(sys.argv[1] if len(sys.argv) > 1 else "说明文档.md")
    dst = Path(sys.argv[2] if len(sys.argv) > 2 else "说明文档.html")
    md = src.read_text(encoding="utf-8")
    body = convert(md)
    doc = f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>复合智能函数逼近控制系统</title>
<style>{CSS}</style>
</head>
<body>
{body}
</body>
</html>
"""
    dst.write_text(doc, encoding="utf-8")
    print(f"已生成 {dst} ({len(doc)} 字节)")


if __name__ == "__main__":
    main()
