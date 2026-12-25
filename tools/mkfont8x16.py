#!/usr/bin/env python3
import sys

def main():
    out_path = sys.argv[1]
    font = bytearray(256 * 16)
    try:
        from PIL import Image, ImageDraw, ImageFont
        im = Image.new("1", (8, 16), 0)
        draw = ImageDraw.Draw(im)
        f = ImageFont.load_default()
        for ch in range(32, 127):
            draw.rectangle((0, 0, 7, 15), fill=0)
            draw.text((0, 2), chr(ch), fill=1, font=f)
            for y in range(16):
                b = 0
                for x in range(8):
                    if im.getpixel((x, y)):
                        b |= 0x80 >> x
                font[ch * 16 + y] = b
    except Exception:
        for ch in range(32, 127):
            for y in range(2, 14):
                font[ch * 16 + y] = 0x3c if (y in (2, 13)) else 0x42
    with open(out_path, "wb") as fp:
        fp.write(b"#ifndef FONT8X16_H\n#define FONT8X16_H\nstatic const unsigned char font8x16[256][16] = {\n")
        for ch in range(256):
            row = ",".join(f"0x{font[ch * 16 + y]:02x}" for y in range(16))
            fp.write(f"{{{row}}},\n".encode())
        fp.write(b"};\n#endif\n")

if __name__ == "__main__":
    main()
