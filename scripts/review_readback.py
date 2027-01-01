"""Open the separately copied PDF on Windows and verify text and rendered pages."""

import sys
from pathlib import Path

import pypdfium2 as pdfium
from PIL import Image


def readback(folder):
    for width in (390, 1280):
        with Image.open(folder / f"results{width}.jpg") as screenshot:
            screenshot.thumbnail((600, 3200))
            screenshot.save(folder / f"preview{width}.jpg", quality=90)
    with pdfium.PdfDocument(folder / "presentation/presentation.pdf") as pdf:
        assert len(pdf) == 16
        sheets = [Image.new("RGB", (1440, 1620), "white") for _ in range(2)]
        for i, page in enumerate(pdf):
            text = page.get_textpage().get_text_bounded()
            clean = "".join(text.split())
            for expected in {
                1: ["308", "3.12"],
                4: ["8.67", "1.16"],
                8: ["0.362", "0.194", "0.168"],
                9: ["907", "73", "60/60", "3f54517"],
                10: ["0.032653"],
                11: ["5.194"],
                12: ["9.500", "5.400"],
                13: ["7.494", "2.006"],
                14: ["67.74", "0.282"],
                15: ["470/470", "345/345"],
            }.get(i, []):
                assert expected in clean, (i + 1, expected, clean)
            image = page.render(scale=1.25).to_pil().convert("RGB")
            image.thumbnail((720, 405))
            assert min(image.convert("L").getextrema()) < 100
            sheets[i // 8].paste(image, ((i % 2) * 720, (i % 8 // 2) * 405))
            print(i + 1, len(clean), image.size)
        for i, sheet in enumerate(sheets):
            sheet.save(folder / f"pdf{i + 1}.jpg", quality=90)


if __name__ == "__main__":
    readback(Path(sys.argv[1]))
