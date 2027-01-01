"""Optional Windows-only presentation checks in an isolated browser profile."""

from pathlib import Path

from playwright.sync_api import sync_playwright

root = Path("docs/review").resolve()
folder = Path("results/pages")
folder.mkdir(exist_ok=True)
errors = []
with sync_playwright() as api:
    edge = Path(r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe")
    browser = api.chromium.launch(executable_path=str(edge), headless=True)
    page = browser.new_page(viewport={"width": 1280, "height": 784})
    page.on("pageerror", lambda error: errors.append(str(error)))
    page.goto((root / "slides.html").as_uri())
    for i in range(page.locator("article").count()):
        slide = page.locator("article").nth(i)
        assert slide.is_visible()
        if i:
            layout = slide.evaluate("""article=>{
              const content=article.querySelector('.inside');
              const bottom=article.querySelector('footer').getBoundingClientRect().top;
              const heading=article.querySelector('h2');
              const wrap=heading.clientHeight/parseFloat(getComputedStyle(heading).lineHeight);
              return [content.scrollWidth-content.clientWidth,
                      Math.round(bottom-content.lastElementChild.getBoundingClientRect().bottom),wrap];
            }""")
            print(i + 1, layout, flush=True)
            if layout[0] > 1 or layout[1] < 0 or layout[2] > 1.2:
                errors.append([i + 1, layout])
        slide.screenshot(path=str(folder / f"slide{i + 1}.jpg"), quality=85)
        page.keyboard.press("ArrowRight")
    assert "5.194초" in page.locator("#retry svg").text_content()
    page.pdf(path=str(folder / "supplement.pdf"), print_background=True, prefer_css_page_size=True)
    page.goto((root / "index.html").as_uri())
    for width in (1280, 390):
        page.set_viewport_size(dict(width=width, height=800))
        assert "5.194초" in page.locator("#retry svg").text_content()
        page.select_option("#phase", "return")
        assert "1396" in page.locator("#metrics").inner_text()
        assert page.locator("#actions tbody tr").count() == 6
        assert page.locator("#runs tbody tr").count() == 6
        assert page.locator("#dynamic tbody tr").count() == 4
        assert page.evaluate("document.documentElement.scrollWidth<=innerWidth+1")
        page.screenshot(path=str(folder / f"results{width}.jpg"), quality=80, full_page=True)
    print("Layout issues",errors,flush=True)
    page.close()
    browser.close()
assert not errors
