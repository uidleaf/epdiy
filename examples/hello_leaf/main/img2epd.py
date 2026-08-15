from PIL import Image
import sys
import os

def convert_image(input_path, output_path="my_image.h", array_name="my_image_data"):
    try:
        img = Image.open(input_path)
    except Exception as e:
        print(f"Error opening image: {e}")
        return

    # 1. Resize and crop to 768x1024 (ED060KC1/XC3 Portrait)
    target_w, target_h = 768, 1024
    
    # Calculate aspect ratios
    img_ratio = img.width / img.height
    target_ratio = target_w / target_h

    if img_ratio > target_ratio:
        # Image is wider, crop the sides
        new_w = int(target_ratio * img.height)
        offset = (img.width - new_w) // 2
        img = img.crop((offset, 0, offset + new_w, img.height))
    else:
        # Image is taller, crop the top/bottom
        new_h = int(img.width / target_ratio)
        offset = (img.height - new_h) // 2
        img = img.crop((0, offset, img.width, offset + new_h))

    # Resize to exact dimensions
    img = img.resize((target_w, target_h), Image.Resampling.LANCZOS)
    
    # 2. Convert to Grayscale
    img = img.convert('L')
    
    # 3. Apply Floyd-Steinberg Dithering to 1-bit (Black/White)
    img = img.convert('1', dither=Image.Dither.FLOYDSTEINBERG)
    
    # 4. Generate C Array (Horizontal, MSB first)
    pixels = img.load()
    
    with open(output_path, 'w') as f:
        f.write("#pragma once\n\n")
        f.write(f"// Image size: {target_w}x{target_h}\n")
        f.write(f"const unsigned char {array_name}[] = {{\n")
        
        byte_val = 0
        bit_cnt = 0
        count = 0
        
        for y in range(target_h):
            f.write("    ")
            for x in range(target_w):
                # Pillow '1' mode: 255 is white, 0 is black.
                # In our driver, we want 1 bit per pixel.
                # Let's map Black to 1, White to 0 (since our set_pixel uses 1 for black)
                # Actually, our draw_bitmap_2bit draws pixels where bit == 1.
                # If we want the image's black pixels to be drawn with 'color' (which is 1=black),
                # we need the bit to be 1 for black pixels.
                is_black = (pixels[x, y] == 0)
                
                if is_black:
                    byte_val |= (1 << (7 - bit_cnt))
                    
                bit_cnt += 1
                
                if bit_cnt == 8:
                    f.write(f"0x{byte_val:02X}, ")
                    byte_val = 0
                    bit_cnt = 0
                    count += 1
            f.write("\n")
            
        f.write("};\n")
    print(f"Success! Saved to {output_path}. Array contains {count} bytes.")

if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python img2epd.py <image_file.jpg/png>")
    else:
        convert_image(sys.argv[1])
