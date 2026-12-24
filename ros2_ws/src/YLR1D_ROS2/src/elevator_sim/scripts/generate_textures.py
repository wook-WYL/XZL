#!/usr/bin/env python3
"""生成按钮数字纹理 PNG + Gazebo material 脚本（PIL）。

纹理是二进制，不入 Git：launch 时生成到临时模型目录。
用法：generate_textures.py <model_dir>，在 <model_dir>/materials/
下写 textures/button_<name>.png 与 scripts/elevator.material。
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from panel_layout import BUTTONS  # noqa: E402


def main(model_dir: str) -> None:
    from PIL import Image, ImageDraw, ImageFont

    tex_dir = os.path.join(model_dir, "materials", "textures")
    scr_dir = os.path.join(model_dir, "materials", "scripts")
    os.makedirs(tex_dir, exist_ok=True)
    os.makedirs(scr_dir, exist_ok=True)
    try:
        font = ImageFont.truetype(
            "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 72)
    except OSError:
        font = ImageFont.load_default()
    material_blocks = []
    for name, label in BUTTONS:
        img = Image.new("RGBA", (128, 128), (0, 0, 0, 0))
        draw = ImageDraw.Draw(img)
        draw.ellipse([4, 4, 124, 124], fill=(60, 62, 70, 255),
                     outline=(200, 205, 215, 255), width=3)
        bbox = draw.textbbox((0, 0), label, font=font)
        draw.text(((128 - bbox[2] + bbox[0]) / 2 - bbox[0],
                   (128 - bbox[3] + bbox[1]) / 2 - bbox[1]),
                  label, font=font, fill=(255, 220, 120, 255))
        img.save(os.path.join(tex_dir, f"button_{name}.png"))
        material_blocks.append(f"""material Elevator/Button_{name}
{{
  technique
  {{
    pass
    {{
      texture_unit
      {{
        texture button_{name}.png
      }}
    }}
  }}
}}""")
    with open(os.path.join(scr_dir, "elevator.material"), "w") as f:
        f.write("\n\n".join(material_blocks) + "\n")
    print(f"generated {len(BUTTONS)} button textures in {tex_dir}")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
