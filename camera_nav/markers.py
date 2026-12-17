"""車体に貼る目印の印刷用ページ（A4、原寸）。"""

import cv2

from .robot_tracker import DICTIONARY

NAMES = ("前（白い①の側）", "左", "後ろ", "右", "上（矢印を前に向ける）")


def marker_svg(marker, size):
    """SVG で描き、印刷の解像度に関係なく正確な大きさにする。"""
    bits = cv2.aruco.generateImageMarker(DICTIONARY, marker, 6) < 128
    quiet = size / 6
    total = size + 2 * quiet
    cells = "".join(f'<rect x="{x}" y="{y}" width="1.01" height="1.01"/>'
                    for y, row in enumerate(bits) for x, black in enumerate(row) if black)
    return (f'<svg width="{total:.2f}mm" height="{total:.2f}mm" viewBox="-1 -1 8 8" '
            f'shape-rendering="crispEdges"><rect x="-1" y="-1" width="8" height="8" fill="#fff" '
            f'stroke="#bbb" stroke-width=".02"/>{cells}</svg>')


def page(size):
    figures = "".join(f"<figure>{marker_svg(i, size)}<figcaption>↑ {i}：{name}</figcaption></figure>"
                      for i, name in enumerate(NAMES))
    return f"""<!doctype html><html lang="ja"><meta charset="utf-8"><title>車体に貼る目印</title>
<style>@page{{size:A4;margin:10mm}}body{{font:12pt "Yu Gothic UI",sans-serif;margin:0}}
figure{{display:inline-block;margin:0 4mm 6mm 0;break-inside:avoid}}svg{{display:block}}</style>
<p>倍率100%で印刷し、黒い四角の一辺が {size:g} mm か測ってください。周りの白い部分を残して切り、ゆがまないよう厚紙に貼ります。</p>
{figures}</html>"""
