import cv2
import numpy as np
from pathlib import Path

def draw_arrow(img, start_pt, tip_pt, color=(255, 255, 255), shaft_th=46, head_len=78, head_half_w=54):
    """Рисует цельную жирную стрелку от start_pt до tip_pt без разрывов."""
    start = np.array(start_pt, dtype=np.float64)
    tip = np.array(tip_pt, dtype=np.float64)
    
    vec = tip - start
    dist = np.linalg.norm(vec)
    if dist <= head_len:
        return

    dir_v = vec / dist
    perp_v = np.array([-dir_v[1], dir_v[0]])

    base_pt = tip - dir_v * head_len
    line_end_pt = tip - dir_v * (head_len - 8)

    cv2.line(img, tuple(start.astype(int)), tuple(line_end_pt.astype(int)), color, shaft_th, lineType=cv2.LINE_AA)

    p1 = tip.astype(np.int32)
    p2 = (base_pt + perp_v * head_half_w).astype(np.int32)
    p3 = (base_pt - perp_v * head_half_w).astype(np.int32)

    cv2.fillPoly(img, [np.array([p1, p2, p3])], color, lineType=cv2.LINE_AA)

def create_blue_square_sign(size=512):
    """Создаёт синий квадратный щит с жирной белой окантовкой."""
    img = np.zeros((size, size, 3), dtype=np.uint8)
    blue = (210, 80, 0)     # Контрастный синий (BGR)
    white = (255, 255, 255)
    
    img[:] = blue
    margin = 20
    cv2.rectangle(img, (margin, margin), (size - margin, size - margin), white, 22, lineType=cv2.LINE_AA)
    return img

def create_red_circle_sign(size=512):
    """Создаёт белый квадратный фон с очень жирным красным кругом внутри."""
    img = np.full((size, size, 3), 255, dtype=np.uint8)
    red = (0, 0, 230)       # Насыщенный красный (BGR)
    center = (size // 2, size // 2)
    radius = size // 2 - 26
    
    # Жирный красный контур круга (48 px)
    cv2.circle(img, center, radius, red, 48, lineType=cv2.LINE_AA)
    return img

def generate_all_signs():
    output_dir = Path(__file__).resolve().parent / "textures"
    output_dir.mkdir(parents=True, exist_ok=True)

    S = 512
    C = S // 2
    white = (255, 255, 255)
    black = (15, 15, 15)
    red = (0, 0, 230)

    # ==========================================
    # 1. СИНИЕ КВАДРАТНЫЕ ЗНАКИ (Жирные стрелки)
    # ==========================================

    # Только прямо
    img_straight = create_blue_square_sign(S)
    draw_arrow(img_straight, (C, 430), (C, 75), white, shaft_th=52, head_len=85, head_half_w=62)
    cv2.imwrite(str(output_dir / "sign_straight.png"), img_straight)

    # Прямо и направо
    img_sr = create_blue_square_sign(S)
    ox = 175
    draw_arrow(img_sr, (ox, 430), (ox, 75), white, shaft_th=46, head_len=76, head_half_w=54)
    draw_arrow(img_sr, (ox, 285), (435, 285), white, shaft_th=46, head_len=76, head_half_w=54)
    cv2.imwrite(str(output_dir / "sign_straight_right.png"), img_sr)

    # Прямо и налево
    img_sl = create_blue_square_sign(S)
    ox = S - 175
    draw_arrow(img_sl, (ox, 430), (ox, 75), white, shaft_th=46, head_len=76, head_half_w=54)
    draw_arrow(img_sl, (ox, 285), (77, 285), white, shaft_th=46, head_len=76, head_half_w=54)
    cv2.imwrite(str(output_dir / "sign_straight_left.png"), img_sl)

    # Прямо, налево и направо
    img_slr = create_blue_square_sign(S)
    draw_arrow(img_slr, (C, 430), (C, 75), white, shaft_th=42, head_len=68, head_half_w=48)
    draw_arrow(img_slr, (C, 295), (68, 295), white, shaft_th=42, head_len=68, head_half_w=48)
    draw_arrow(img_slr, (C, 295), (444, 295), white, shaft_th=42, head_len=68, head_half_w=48)
    cv2.imwrite(str(output_dir / "sign_straight_left_right.png"), img_slr)

    # ==========================================
    # 2. КРАСНЫЕ КРУГЛЫЕ ЗАПРЕЩАЮЩИЕ ЗНАКИ
    # ==========================================

    # Въезд запрещён («Кирпич» — красный круг с толстым белым прямоугольником)
    img_no_entry = np.full((S, S, 3), 255, dtype=np.uint8)
    cv2.circle(img_no_entry, (C, C), S // 2 - 16, red, -1, lineType=cv2.LINE_AA)
    cv2.rectangle(img_no_entry, (90, 195), (S - 90, S - 195), white, -1, lineType=cv2.LINE_AA)
    cv2.imwrite(str(output_dir / "sign_no_entry.png"), img_no_entry)

    # Поворот направо запрещён
    img_no_right = create_red_circle_sign(S)
    cv2.line(img_no_right, (195, 375), (195, 225), black, 44, lineType=cv2.LINE_AA)
    draw_arrow(img_no_right, (173, 225), (385, 225), black, shaft_th=44, head_len=70, head_half_w=50)
    # Жирная красная перечёркивающая полоса (42 px)
    cv2.line(img_no_right, (105, 105), (S - 105, S - 105), red, 42, lineType=cv2.LINE_AA)
    cv2.imwrite(str(output_dir / "sign_no_right.png"), img_no_right)

    # Поворот налево запрещён
    img_no_left = create_red_circle_sign(S)
    cv2.line(img_no_left, (S - 195, 375), (S - 195, 225), black, 44, lineType=cv2.LINE_AA)
    draw_arrow(img_no_left, (S - 173, 225), (127, 225), black, shaft_th=44, head_len=70, head_half_w=50)
    # Жирная красная перечёркивающая полоса (42 px)
    cv2.line(img_no_left, (S - 105, 105), (105, S - 105), red, 42, lineType=cv2.LINE_AA)
    cv2.imwrite(str(output_dir / "sign_no_left.png"), img_no_left)

    print(f"Все 7 знаков с увеличенной толщиной линий сохранены в: {output_dir}")

if __name__ == "__main__":
    generate_all_signs()
