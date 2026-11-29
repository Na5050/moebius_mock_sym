import os
import glob
from PIL import Image

# Укажите путь к вашей папке с текстурами (по умолчанию текущая папка или ./textures)
TARGET_DIR = "textures"

png_files = glob.glob(os.path.join(TARGET_DIR, "*.png"))

if not png_files:
    print(f"В папке '{TARGET_DIR}' не найдено ни одного PNG-файла.")
else:
    for file_path in png_files:
        with Image.open(file_path) as img:
            print(f"{os.path.basename(file_path)}: был {img.mode} -> ", end="")
            if img.mode != "RGBA":
                rgba_img = img.convert("RGBA")
                rgba_img.save(file_path, "PNG")
                print("переведён в RGBA")
            else:
                print("уже RGBA (пропущен)")
