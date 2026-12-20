async page => {
  await page.route('**/api/lantern/**', route => route.fulfill({
    json: { brightness: 36, intensity: 65, enabled: true, saved: false },
  }));
  await page.route('**/api/lantern/**', route => route.fulfill({
    json: { brightness: 36, intensity: 65, enabled: true, saved: false },
  }));
  await page.route('**/api/lantern.json', route => route.fulfill({
    json: { brightness: 35, intensity: 65, enabled: true, saved: false },
  }));
  await page.reload();
  await page.locator('#brightness:enabled').waitFor();
  const results = [];
  for (const [width, height] of [[320,480], [320,568], [375,667], [390,664],
    [390,844], [430,932], [568,320], [667,375], [844,390], [1280,800]]) {
    await page.setViewportSize({ width, height });
    const check = await page.evaluate(() => {
      const root = document.documentElement;
      const main = document.querySelector('main');
      const clipped = [...document.querySelectorAll('section, label, input, button, #status, footer')]
        .filter(element => {
          const r = element.getBoundingClientRect();
          return r.top < 0 || r.left < 0 || r.bottom > innerHeight + 1 || r.right > innerWidth + 1;
        }).map(element => element.id || element.tagName);
      return { clipped, width: root.scrollWidth, height: root.scrollHeight,
        mainHeight: main.scrollHeight, availableHeight: main.clientHeight };
    });
    if (check.clipped.length || check.width > width || check.height > height || check.mainHeight > check.availableHeight + 1)
      throw new Error(`${width}x${height}: ${JSON.stringify(check)}`);
    results.push(`${width}x${height}: all controls visible, no overflow`);
  }
  await page.setViewportSize({ width: 390, height: 664 });
  await page.locator('#brightness').focus();
  await page.keyboard.press('ArrowRight');
  if (await page.locator('#brightness').inputValue() !== '36') throw new Error('Keyboard slider input failed');
  await page.waitForFunction(() => document.querySelector('#status').textContent.startsWith('Light updated.'));
  console.log(results.join('\n'));
}
