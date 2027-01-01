"""Verify isolated, scriptless Korean HTML, script and PDF with Windows Edge and PDFium."""

import hashlib
import shutil
import sys
from pathlib import Path

import pypdfium2 as pdfium
from PIL import Image
from playwright.sync_api import sync_playwright

root = Path(sys.argv[1])
root.mkdir(exist_ok=False)


def isolated(path):
    dst = root / path.stem / path.name
    dst.parent.mkdir()
    shutil.copyfile(path, dst)
    print(path.name, hashlib.sha256(dst.read_bytes()).hexdigest())
    return dst.resolve()


src = Path(sys.argv[2]) if len(sys.argv) > 2 else Path("docs/search-timing")
with sync_playwright() as api:
    browser = api.chromium.launch(
        executable_path=r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"
    )
    page = browser.new_page(offline=True, java_script_enabled=False)
    page.goto(isolated(src / "results.html").as_uri())
    assert page.locator("script,[src],link").count() == 0
    for width in (390, 1280):
        page.set_viewport_size(dict(width=width, height=750))
        assert page.evaluate("document.documentElement.scrollWidth") <= width
        print("offline", width)
        page.screenshot(path=str(root / f"html{width}.jpg"), quality=85)
    page.emulate_media(media="print")
    slides = page.locator("article")
    n = slides.count()
    assert n == 21
    by_page = {
        4: ["39", "31", "40", "30"],
        19: ["125", "706", "178.78", "8.29", "522"],
        20: ["30.524", "65", "13"],
        21: ["332", "3.73", "769"],
        5: ["정지 명령부터", "16.26", "4.31"],
        6: ["사진 합성", "모의 손 특징", "주먹 등장부터", "3.12", "6.54", "1.800"],
        7: ["첫 표본", "9.002", "−41.95", "−80.01", "+0.007"],
        10: ["9.000", "완전 모의"],
    }

    if src.name == "search-timing":
        by_page[17] = ["후퇴 2초에 유지 명령", "별도 기록", "2.094초", "실물 정지 보장"]
        by_page[20] += [
            "영상 신호 시각은 30.524초",
            "정지 요청은 1.322초",
            "1.200초",
            "1.630초",
            "손 미검출",
            "이미 이동 중",
        ]
        by_page[21] += [
            "정지 의도 정답",
            "자동은 1프레임",
            "각각 1동작",
            "추가 제동은 없",
        ]

    def verify(i, content):
        if i == 6:
            assert "2쪽" not in content and "6쪽" not in content
        for token in by_page.get(i, []):
            assert "".join(token.split()) in "".join(content.split()), (i, token)

    for i in range(n):
        a = slides.nth(i)
        verify(i + 1, a.inner_text())
        space = a.evaluate(
            'a=>a.querySelector("footer").getBoundingClientRect().top-a.querySelector("footer").previousElementSibling.getBoundingClientRect().bottom'
        )
        print(i + 1, round(space))
        assert space > 0 and a.evaluate(
            "a=>a.scrollWidth<=a.clientWidth && a.scrollHeight<=a.clientHeight"
        )
    page.pdf(
        path=str(root / "presentation.pdf"),
        print_background=True,
        prefer_css_page_size=True,
    )
    page.emulate_media(media="screen")
    page.goto(isolated(src / "script.txt").as_uri())
    text = page.locator("body").inner_text()
    assert "�" not in text and all(f"{i}. " in text for i in range(1, n + 1))
    for i in by_page:
        verify(i, text.split(f"\n{i}. ", 1)[1].split(f"\n{i + 1}. ", 1)[0])
    page.screenshot(path=str(root / "notes.jpg"), quality=85)
    browser.close()
with pdfium.PdfDocument(isolated(root / "presentation.pdf")) as pdf:
    assert len(pdf) == n
    alltext = ""
    for i, p in enumerate(pdf):
        content = p.get_textpage().get_text_bounded()
        verify(i + 1, content)
        alltext += content
        if i % 6 == 0:
            sheet = Image.new("RGB", (1280, 1080), "white")
        img = p.render(scale=1.0).to_pil().convert("RGB")
        img.thumbnail((640, 360))
        sheet.paste(img, (640 * (i % 2), 360 * ((i % 6) // 2)))
        if i % 6 == 5 or i + 1 == n:
            sheet.save(root / f"pages{i // 6}.jpg", quality=93)
    for key in [
        "965",
        "8.50",
        "0.002",
        "1,396",
        "0.282",
        "최소간격",
        "38.5",
        "1.808",
        "1.840",
    ]:
        assert key in "".join(alltext.split()) and key in "".join(text.split()), key
    print("pdf", n, "script", len(text))
