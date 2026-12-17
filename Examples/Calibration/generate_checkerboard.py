#!/usr/bin/env python3
"""生成可按实际尺寸打印的相机标定棋盘格 PDF 或 SVG（A4 横向）。"""

import argparse
from pathlib import Path
from xml.etree.ElementTree import Element, SubElement, ElementTree


def write_pdf(path, cols, rows, square_mm, page_width, page_height, offset_x, offset_y):
    """直接输出矢量 PDF；PDF 坐标原点位于页面左下角。"""
    pt_per_mm = 72 / 25.4
    commands = ["0 0 0 rg"]
    for row in range(rows):
        for col in range(cols):
            if (row + col) % 2 == 0:
                x = (offset_x + col * square_mm) * pt_per_mm
                y = (page_height - offset_y - (row + 1) * square_mm) * pt_per_mm
                side = square_mm * pt_per_mm
                commands.append("{:.6f} {:.6f} {:.6f} {:.6f} re f".format(x, y, side, side))
    stream = ("\n".join(commands) + "\n").encode("ascii")
    objects = [
        b"<< /Type /Catalog /Pages 2 0 R >>",
        b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>",
        ("<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {:.6f} {:.6f}] "
         "/Contents 4 0 R >>".format(page_width * pt_per_mm, page_height * pt_per_mm)).encode("ascii"),
        ("<< /Length {} >>\nstream\n".format(len(stream))).encode("ascii")
        + stream + b"endstream",
    ]
    data = bytearray(b"%PDF-1.4\n")
    offsets = [0]
    for number, obj in enumerate(objects, start=1):
        offsets.append(len(data))
        data.extend("{} 0 obj\n".format(number).encode("ascii") + obj + b"\nendobj\n")
    xref_offset = len(data)
    data.extend("xref\n0 {}\n0000000000 65535 f \n".format(len(offsets)).encode("ascii"))
    for offset in offsets[1:]:
        data.extend("{:010d} 00000 n \n".format(offset).encode("ascii"))
    data.extend(("trailer\n<< /Size {} /Root 1 0 R >>\nstartxref\n{}\n%%EOF\n"
                 .format(len(offsets), xref_offset)).encode("ascii"))
    path.write_bytes(data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cols", type=int, default=10, help="方格列数，默认 10（9 个内角点）")
    parser.add_argument("--rows", type=int, default=7, help="方格行数，默认 7（6 个内角点）")
    parser.add_argument("--square-mm", type=float, default=25, help="方格边长，单位 mm，默认 25")
    parser.add_argument("--output", type=Path, default=Path(__file__).with_name("checkerboard_10x7_25mm_A4.pdf"), help="输出 PDF 或 SVG 文件")
    args = parser.parse_args()

    page_width, page_height = 297, 210  # A4 横向，单位 mm
    board_width = args.cols * args.square_mm
    board_height = args.rows * args.square_mm
    if args.cols < 2 or args.rows < 2 or args.square_mm <= 0:
        parser.error("方格行列数必须至少为 2，边长必须大于 0")
    if board_width > page_width - 20 or board_height > page_height - 20:
        parser.error("图案太大，A4 横向无法留出至少 10 mm 的白边")
    if args.output.suffix.lower() not in (".pdf", ".svg"):
        parser.error("输出文件扩展名必须为 .pdf 或 .svg")
    offset_x = (page_width - board_width) / 2
    offset_y = (page_height - board_height) / 2

    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.output.suffix.lower() == ".pdf":
        write_pdf(args.output, args.cols, args.rows, args.square_mm,
                  page_width, page_height, offset_x, offset_y)
    else:
        svg_ns = "http://www.w3.org/2000/svg"
        root = Element("{%s}svg" % svg_ns, {
            "width": "%smm" % page_width,
            "height": "%smm" % page_height,
            "viewBox": "0 0 %s %s" % (page_width, page_height),
        })
        SubElement(root, "{%s}rect" % svg_ns, {
            "x": "0", "y": "0", "width": str(page_width), "height": str(page_height), "fill": "white",
        })
        for row in range(args.rows):
            for col in range(args.cols):
                if (row + col) % 2 == 0:
                    SubElement(root, "{%s}rect" % svg_ns, {
                        "x": "%g" % (offset_x + col * args.square_mm),
                        "y": "%g" % (offset_y + row * args.square_mm),
                        "width": "%g" % args.square_mm,
                        "height": "%g" % args.square_mm,
                        "fill": "black",
                    })
        ElementTree(root).write(str(args.output), encoding="utf-8", xml_declaration=True)
    print("已生成：{}".format(args.output))
    print("A4 横向；{}×{} 个方格，{} mm/格，图案 {}×{} mm；内角点 {}×{}。".format(
        args.cols, args.rows, args.square_mm, board_width, board_height,
        args.cols - 1, args.rows - 1))
    print("打印选择实际大小/100%，禁用适应页面；打印后测量方格边长。")


if __name__ == "__main__":
    main()
