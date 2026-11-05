"""在已启用目标的隔离网关上检查 G1 网页目标发布，不连接执行器。"""
import argparse
import json
from pathlib import Path
from playwright.sync_api import expect, sync_playwright


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://127.0.0.1:8876')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(headless=True, args=['--enable-unsafe-swiftshader'])
        page = browser.new_page(viewport={'width': 1440, 'height': 960})
        with page.expect_response(lambda response: response.url.endswith('/api/v1/config')) as config_response:
            page.goto(args.url, wait_until='networkidle')
        config = config_response.value.json()
        assert config['goals']['enabled'] is True
        assert config['goals']['topic'] == '/g1/goal_pose'
        expect(page.get_by_text('网页已连接', exact=True)).to_be_visible()
        page.get_by_role('tab', name='实时二维地图', exact=True).click()
        page.get_by_role('button', name='设置目标', exact=True).click()
        page.get_by_role('button', name='输入坐标', exact=True).click()
        page.get_by_label('目标 X', exact=True).fill('1.2')
        page.get_by_label('目标 Y', exact=True).fill('-0.4')
        with page.expect_response(lambda response: response.url.endswith('/api/v1/goals')) as published:
            page.get_by_role('button', name='发布目标', exact=True).click()
        assert published.value.status == 202
        receipt = published.value.json()
        assert receipt['navigation_result'] == 'not_evaluated'
        assert receipt['topic'] == '/g1/goal_pose'
        assert receipt['message']['header']['frame_id'] == 'map'
        assert receipt['message']['pose']['position']['x'] == 1.2
        assert receipt['message']['pose']['position']['y'] == -0.4
        expect(page.get_by_role('button', name='目标已发布', exact=True)).to_be_disabled()
        page.screenshot(path=str(args.output / 'goal-published.png'))
        (args.output / 'result.json').write_text(json.dumps(receipt, ensure_ascii=False, indent=2), encoding='utf-8')
        browser.close()
    print('G1 planning goal UI passed; receipt confirms publication only.')


if __name__ == '__main__':
    main()
