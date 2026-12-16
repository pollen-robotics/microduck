"""Draw `head-<colour>-<pattern>.webp`, the heads the cards are drawn with, from the app's own code.

The app places every sticker by hand on each shell (`src/screens/ShellHead.tsx`), and this renders
that component rather than copying its tables here. Run it again when the app gains a colour or a
pattern, with the app's dev server up (`npm run dev` in microduck-app):

    VETBOOK_CHROME=chrome python make_heads.py [http://localhost:1420]
"""

import base64
import os
import sys
from pathlib import Path

from playwright.sync_api import sync_playwright

HERE = Path(__file__).parent
WIDTH = 640

SETUP = """async (width) => {
  const load = (path) => import(path);
  const [dom, react, head, looks, colours] = await Promise.all([
    load('/@id/react-dom/client'), load('/@id/react'), load('/src/screens/ShellHead.tsx'),
    load('/src/robot/looks.ts'), load('/src/robot/colours.ts'), load('/src/screens/setup.css'),
  ]);
  const client = dom.createRoot ? dom : dom.default;
  const { createElement } = react.createElement ? react : react.default;
  document.documentElement.style.background = document.body.style.background = 'transparent';
  document.body.innerHTML = '<div id="head" style="position:fixed;left:0;top:0;z-index:99"></div>';
  const root = client.createRoot(document.getElementById('head'));
  window.draw = async (colour, pattern) => {
    root.render(createElement(head.default, { colour, pattern, width }));
    await new Promise((r) => setTimeout(r, 100));
    await Promise.all([...document.images].map((i) => i.decode()));
    await new Promise((r) => setTimeout(r, 100));
  };
  window.webp = async (png) => {
    const img = new Image();
    img.src = 'data:image/png;base64,' + png;
    await img.decode();
    const c = document.createElement('canvas');
    c.width = img.width;
    c.height = img.height;
    c.getContext('2d').drawImage(img, 0, 0);
    return c.toDataURL('image/webp', 0.9).split(',')[1];
  };
  return [colours.COLOURS, looks.PATTERNS];
}"""


def main() -> None:
    url = sys.argv[1] if len(sys.argv) > 1 else "http://localhost:1420"
    with sync_playwright() as p:
        browser = p.chromium.launch(channel=os.environ.get("VETBOOK_CHROME") or None)
        page = browser.new_page(viewport={"width": 800, "height": 700})
        page.goto(url + "/?mock=welcome", wait_until="networkidle")
        colours, patterns = page.evaluate(SETUP, WIDTH)
        for colour in colours:
            for pattern in patterns:
                page.evaluate("([c, p]) => window.draw(c, p)", [colour, pattern])
                png = page.locator("#head .shell-head").screenshot(omit_background=True)
                webp = page.evaluate("(b) => window.webp(b)", base64.b64encode(png).decode())
                out = HERE / f"head-{colour}-{pattern}.webp"
                out.write_bytes(base64.b64decode(webp))
                print(out.name, out.stat().st_size)
        browser.close()


if __name__ == "__main__":
    main()
