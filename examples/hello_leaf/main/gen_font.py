import os
from PIL import Image, ImageDraw, ImageFont

def generate_glyph(char, font_path, size=32):
    img = Image.new('1', (size, size), 0) # 0 is black background
    draw = ImageDraw.Draw(img)
    try:
        font = ImageFont.truetype(font_path, size)
    except IOError:
        return None
    
    # Draw text white on black
    # Get bounding box to center it
    bbox = draw.textbbox((0, 0), char, font=font)
    w = bbox[2] - bbox[0]
    h = bbox[3] - bbox[1]
    x = (size - w) // 2
    y = (size - h) // 2 - bbox[1]
    
    draw.text((x, y), char, font=font, fill=1)
    
    pixels = img.load()
    array_str = f"const uint8_t glyph_{char}_32x32[128] = {{\n    "
    count = 0
    
    for py in range(size):
        for px_group in range(size // 8):
            byte_val = 0
            for bit in range(8):
                px = px_group * 8 + bit
                # We want 1 for drawn pixels (white in our PIL image)
                if pixels[px, py] == 1:
                    byte_val |= (1 << (7 - bit))
            
            array_str += f"0x{byte_val:02X}, "
            count += 1
            if count % 8 == 0:
                array_str += "\n    "
                
    array_str += "};\n"
    return array_str

import sys

font_to_use = None
text_to_gen = "相册"

if len(sys.argv) > 2:
    text_to_gen = sys.argv[1]
    font_to_use = sys.argv[2]
else:
    font_paths = [
        "C:/Windows/Fonts/msyh.ttc",
        "C:/Windows/Fonts/msyh.ttf",
        "C:/Windows/Fonts/simhei.ttf",
        "C:/Windows/Fonts/simsun.ttc"
    ]
    for fp in font_paths:
        if os.path.exists(fp):
            font_to_use = fp
            break

if font_to_use:
    for char in text_to_gen:
        print(generate_glyph(char, font_to_use))
else:
    print("No font found.")
