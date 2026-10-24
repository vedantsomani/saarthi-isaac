"""Inspect official campus PDFs and retain a hash-bound, offline reference inventory."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path


SOURCES = {
    "official_landuse_policy_2024.pdf": "https://www.bennett.edu.in/wp-content/uploads/2024/05/7.1.5_Policy.pdf",
    "official_roadmap_2023.pdf": "https://www.bennett.edu.in/wp-content/uploads/2023/04/BUMUN2023.pdf",
}


def main():
    import pymupdf
    from PIL import Image, ImageDraw
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--directory", type=Path, default=Path("logs/bennett_references"))
    args = parser.parse_args()
    inventory = {"schema_version": 1, "exact_replica_verified": False, "sources": []}
    for filename, url in SOURCES.items():
        file = args.directory / filename
        if not file.exists():
            raise FileNotFoundError(f"Download {url} to {file} before inspection")
        doc = pymupdf.open(file)
        columns = 6
        rows = (len(doc) + columns - 1) // columns
        sheet = Image.new("RGB", (columns * 250, rows * 330), "#e5e5e5")
        draw = ImageDraw.Draw(sheet)
        pages = []
        for index, page in enumerate(doc):
            pix = page.get_pixmap(matrix=pymupdf.Matrix(0.35,0.35), alpha=False)
            image = Image.frombytes("RGB", (pix.width,pix.height), pix.samples)
            image.thumbnail((240,295))
            x,y = index % columns * 250, index // columns * 330
            sheet.paste(image, (x,y+25))
            draw.text((x+5,y+5), f"Page {index+1}", fill="black")
            pages.append({"page": index+1, "size_points": [page.rect.width,page.rect.height],
                          "text_characters": len(page.get_text()), "vector_paths": len(page.get_drawings())})
        sheet.save(args.directory / (file.stem + "_contact.png"))
        inventory["sources"].append({"file": filename, "url": url,
                                    "sha256": hashlib.sha256(file.read_bytes()).hexdigest(), "pages": pages})
        print(f"Inspected {filename}: {len(doc)} pages")
        doc.close()
    (args.directory / "source_inventory.json").write_text(json.dumps(inventory,indent=2)+"\n", encoding="utf-8")


if __name__ == "__main__":
    main()
