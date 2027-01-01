"""Render and check the portable files on Windows in the dedicated .render environment."""

import argparse
import hashlib
import shutil
from pathlib import Path

from playwright.sync_api import sync_playwright


def verify(folder: Path):
    folder.mkdir(parents=True, exist_ok=False)
    root = Path("docs/closeout")
    errors = []

    def isolate(src):
        target = folder / src.stem / src.name
        target.parent.mkdir()
        shutil.copyfile(src, target)
        assert list(target.parent.iterdir()) == [target]
        print(src.name, hashlib.sha256(target.read_bytes()).hexdigest())
        return target.resolve()

    with sync_playwright() as api:
        edge = Path(r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe")
        browser = api.chromium.launch(executable_path=str(edge), headless=True)
        context = browser.new_context(
            viewport={"width": 1280, "height": 784}, offline=True
        )
        page = context.new_page()
        page.on("pageerror", lambda err: errors.append(str(err)))
        page.on(
            "request",
            lambda req: errors.append(req.url)
            if req.resource_type != "document"
            else None,
        )
        page.goto(isolate(root / "results.html").as_uri())
        assert not page.locator("[src], link, a[href]:not([href^='#'])").count()
        for width in (1280, 390):
            page.set_viewport_size(dict(width=width, height=800))
            page.select_option("#phase", "return")
            assert "1396" in page.locator("#metrics").inner_text()
            page.select_option("#phase", "step")
            for table, count in dict(
                actions=6, runs=6, dynamic=4, geometry=4, baseline=2
            ).items():
                assert page.locator(f"#{table} tbody tr").count() == count
            assert page.evaluate("document.documentElement.scrollWidth <= innerWidth+1")
            assert all(
                word in page.locator("body").inner_text()
                for word in (
                    "7.494",
                    "3f54517",
                    "907",
                    "73",
                    "60/60",
                    "0.282",
                    "470",
                    "345",
                )
            )
            assert "5.194" in page.locator("#retry svg").text_content()
            page.screenshot(
                path=str(folder / f"results{width}.jpg"), full_page=True, quality=80
            )
            print("standalone", width, "ok")
        page.set_viewport_size(dict(width=1280, height=784))
        page.goto(isolate(root / "slides.html").as_uri())
        slides = page.locator("article")
        count = slides.count()
        for i in range(count):
            slide = slides.nth(i)
            assert slide.is_visible()
            if i:
                layout = slide.evaluate("""a=>{
                    const b=a.querySelector('.inside'), h=b.querySelector('h2'), f=a.querySelector('footer');
                    return [b.scrollWidth-b.clientWidth,Math.round(f.getBoundingClientRect().top-b.lastElementChild.getBoundingClientRect().bottom),
                     h.clientHeight/parseFloat(getComputedStyle(h).lineHeight),f.scrollWidth-f.clientWidth];
                }""")
                print(i + 1, layout)
                if layout[0] > 1 or layout[1] < 0 or layout[2] > 1.2 or layout[3] > 1:
                    errors.append([i + 1, layout])
            page.screenshot(path=str(folder / f"s{i + 1}.jpg"), quality=84)
            page.keyboard.press("ArrowRight")
        page.pdf(
            path=str(folder / "presentation.pdf"),
            print_background=True,
            prefer_css_page_size=True,
        )
        isolate(folder / "presentation.pdf")
        page.goto(isolate(root / "script.txt").as_uri())
        script = page.locator("body").inner_text()
        assert "7.494" in script and "정지" in script and "�" not in script
        assert all(f"{i}. " in script for i in range(1, count + 1))
        page.screenshot(path=str(folder / "script.jpg"), quality=85)
        assert all(
            word in script for word in ("0.282", "345", "470", "907", "73", "3f54517")
        )
        print("script", len(script), "chars", count, "slides", errors)
        browser.close()
    assert not errors, errors


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    verify(ap.parse_args().folder)
