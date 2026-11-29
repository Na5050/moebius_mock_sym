import os
from PIL import Image, ImageDraw

# Папка, куда сохранятся картинки (по умолчанию ./textures)
OUTPUT_DIR = "textures"
os.makedirs(OUTPUT_DIR, exist_ok=True)

# Размер изображения (соотношение 1:3 под вертикальный светофор, или сделайте 256x256, если sign_w == sign_h)
WIDTH, HEIGHT = 256, 768

# Цвета (RGB)
BG_COLOR = (30, 30, 35)          # Тёмно-серый корпус светофора
BORDER_COLOR = (15, 15, 18)      # Рамка корпуса
OFF_COLORS = {
    "red": (65, 20, 20),         # Потухший красный
    "yellow": (65, 55, 15),      # Потухший жёлтый
    "green": (15, 65, 25),       # Потухший зелёный
}
ON_COLORS = {
    "red": (255, 25, 25),        # Яркий красный
    "yellow": (255, 210, 0),     # Яркий жёлтый
    "green": (20, 255, 60),      # Яркий зелёный
}

# Комбинации фаз светофора
STATES = {
    "tl_red.png": ["red"],
    "tl_red_yellow.png": ["red", "yellow"],
    "tl_green.png": ["green"],
    "tl_yellow.png": ["yellow"],
    "tl_off.png": [],
}

def draw_traffic_light(active_lamps, filename):
    img = Image.new("RGB", (WIDTH, HEIGHT), BG_COLOR)
    draw = ImageDraw.Draw(img)

    # Рисуем внешнюю рамку корпуса
    draw.rectangle([4, 4, WIDTH - 5, HEIGHT - 5], outline=BORDER_COLOR, width=8)

    # Центры трёх секций по вертикали (верх, середина, низ)
    cx = WIDTH // 2
    radius = int(WIDTH * 0.34)
    positions_y = {
        "red": int(HEIGHT * 0.18),
        "yellow": int(HEIGHT * 0.50),
        "green": int(HEIGHT * 0.82),
    }

    for lamp_name, cy in positions_y.items():
        # Козырёк / ободок вокруг секции
        draw.ellipse(
            [cx - radius - 8, cy - radius - 8, cx + radius + 8, cy + radius + 8],
            fill=(10, 10, 12)
        )
        # Сама лампа (активная или потухшая)
        color = ON_COLORS[lamp_name] if lamp_name in active_lamps else OFF_COLORS[lamp_name]
        draw.ellipse(
            [cx - radius, cy - radius, cx + radius, cy + radius],
            fill=color
        )

    save_path = os.path.join(OUTPUT_DIR, filename)
    img.save(save_path)
    print(f"Сохранено: {save_path}")

if __name__ == "__main__":
    for fname, active in STATES.items():
        draw_traffic_light(active, fname)
