"""Browser checks against a DEMO server only. Never run against live controls."""
import argparse
import json
import os
from pathlib import Path
import urllib.request
from playwright.sync_api import sync_playwright,expect

parser=argparse.ArgumentParser()
parser.add_argument('--url',default='http://127.0.0.1:8099')
parser.add_argument('--code-file',type=Path,required=True)
parser.add_argument('--output',type=Path,required=True)
args=parser.parse_args()
with urllib.request.urlopen(args.url+'/api/health') as response:
    assert json.load(response)['demo'] is True,'Refuse to click controls on a LIVE server'
code=json.loads(args.code_file.read_text())['code']
args.output.mkdir(parents=True,exist_ok=True)
with sync_playwright() as p:
    browser=p.chromium.launch(headless=True,args=['--no-sandbox'],**({'executable_path':os.environ['WEB_TEST_CHROME']} if os.environ.get('WEB_TEST_CHROME') else {}))
    context=browser.new_context(viewport={'width':1440,'height':1120},device_scale_factor=1)
    page=context.new_page();errors=[]
    page.on('pageerror',lambda error:errors.append(str(error)))
    page.goto(args.url+'/#code='+code)
    expect(page.locator('#app')).to_be_visible(timeout=10000)
    expect(page.locator('#demoBar')).to_be_visible()
    expect(page.locator('#tab-home')).to_be_visible()
    page.locator('[data-tab="operate"]').click()
    expect(page.locator('[data-start="super_example"]')).to_be_disabled()
    expect(page.locator('#operateStatus')).to_be_visible()
    expect(page.locator('.flight-overview')).to_be_hidden()
    assert page.locator('#tab-operate .description, #tab-operate .alias').count()==0
    assert page.locator('#epicProfile option').all_text_contents()==[
        '체육관','공통','프론티어 · 전체','프론티어 · 단일 층','프론티어 · 단일 층 (문틈 시험)','숲','계단 시험'
    ]
    page.locator('.epic-boundary summary').click()
    front = page.locator('[name="box-0-up-0"]')
    floor = page.get_by_label('탐사 하한 · Z 최소')
    expect(front).to_have_value('36')
    expect(floor).to_have_value('0.3')
    expect(page.locator('[name="box-0-up-2"]')).to_have_value('16.5')
    front.fill('35.5')
    floor.fill('0.5')
    page.locator('#epicBoundarySave').click()
    expect(page.locator('#epicBoundaryNote')).to_contain_text('저장됨')
    page.reload()
    expect(page.locator('#app')).to_be_visible()
    page.locator('[data-tab="operate"]').click()
    page.locator('.epic-boundary summary').click()
    expect(front).to_have_value('35.5')
    expect(floor).to_have_value('0.5')
    page.locator('#epicBoundaryReset').click()
    expect(front).to_have_value('36')
    expect(floor).to_have_value('0.3')
    expect(page.locator('#epicBoundaryNote')).to_contain_text('복원')
    page.locator('#epicProfile').select_option('common')
    expect(front).to_have_value('50')
    expect(page.get_by_label('뒤 · X 최소')).to_have_value('-0.2')
    expect(page.get_by_label('오른쪽 · Y 최소')).to_have_value('-5')
    expect(page.get_by_label('왼쪽 · Y 최대')).to_have_value('5')
    page.locator('#epicProfile').select_option('frontier_single_floor')
    expect(page.locator('#epicBoundaryFields fieldset')).to_have_count(2)
    page.locator('.epic-boundary summary').click()
    page.locator('#epicProfile').select_option('forest')
    page.locator('#epicProfile').select_option('staircase')
    page.locator('[data-start="super"]').click()
    expect(page.locator('#epicProfile')).to_be_disabled(timeout=5000)
    expect(page.locator('#epicProfile')).to_have_value('staircase')
    expect(page.locator('#epicNativeState')).to_contain_text('WAIT_TRIGGER',timeout=5000)
    expect(page.locator('#epicNativeState')).to_contain_text('계단 시험')
    expect(page.locator('[data-start="livo"]')).to_be_disabled(timeout=5000)
    expect(page.locator('#armedBadge')).to_have_text('시동 OFF',timeout=5000)
    page.locator('[data-demo="offboard"]').click()
    expect(page.locator('#modeBadge')).to_have_text('Offboard',timeout=5000)
    expect(page.locator('[data-start="super_example"]')).to_be_enabled()
    page.locator('[data-tab="missions"]').click()
    page.locator('[data-start="super_example"]').click()
    expect(page.locator('#confirmDialog')).to_be_visible()
    page.locator('#confirmButton').click()
    expect(page.locator('#toast')).to_contain_text('실행 요청')
    page.wait_for_timeout(1600)
    page.locator('[data-tab="operate"]').click()
    assert page.locator('#exploreCards [data-stop]').first.is_disabled(),'Cannot stop the shared EPIC stack while armed'
    expect(page.locator('#ssdFree')).to_contain_text('GiB')
    page.screenshot(path=str(args.output/'web_control_desktop.png'),full_page=True)
    page.locator('[data-tab="data"]').click()
    page.locator('#bagMode').select_option('bag_epic')
    page.locator('#recordButton').click()
    expect(page.locator('#recordButton')).to_contain_text('녹화 종료',timeout=5000)
    expect(page.locator('#bagMode')).to_be_disabled()
    page.locator('#recordButton').click()
    expect(page.locator('#recordButton')).to_have_text('녹화 시작',timeout=5000)
    page.locator('[data-start="zcomm_super_lio"]').click()
    expect(page.locator('[data-start="zcomm_fast_livo"]')).to_be_disabled(timeout=5000)
    page.locator('[data-tab="logs"]').click()
    page.wait_for_timeout(1000)
    assert 0 < page.locator('#jobList .job-row').count() <= 5
    page.screenshot(path=str(args.output/'web_control_logs.png'),full_page=True)
    # A second browser/phone observes the same running tasks, never restarts them.
    mobile=browser.new_context(viewport={'width':390,'height':844},device_scale_factor=1,is_mobile=True,has_touch=True)
    phone=mobile.new_page();phone.on('pageerror',lambda error:errors.append(str(error)))
    phone.goto(args.url+'/#code='+code)
    expect(phone.locator('#app')).to_be_visible(timeout=10000)
    expect(phone.locator('#tab-home')).to_be_visible()
    phone.locator('[data-tab="operate"]').click()
    expect(phone.locator('#modeBadge')).to_have_text('Offboard',timeout=5000)
    assert phone.evaluate('document.documentElement.scrollWidth <= window.innerWidth'), 'Mobile horizontal overflow'
    phone.screenshot(path=str(args.output/'web_control_mobile.png'),full_page=False)
    phone.locator('[data-tab="data"]').click()
    assert phone.evaluate('document.documentElement.scrollWidth <= window.innerWidth')
    phone.screenshot(path=str(args.output/'web_control_mobile_data.png'),full_page=False)
    # Log out does not stop any ROS-like job (DEMO jobs here).
    phone.locator('#logoutButton').click();expect(phone.locator('#loginScreen')).to_be_visible()
    expect(page.locator('#modeBadge')).to_have_text('Offboard')
    for data, shown in (
        ({'active':False,'fsm':'WAIT_TRIGGER','reason':'COMPLETE_HOLD','state':'HOLD_OR_WAIT'},'FINISH'),
        ({'active':False,'fsm':'WAIT_TRIGGER','reason':'COMPLETE_HOLD','state':'READY_RC7'},'FINISH'),
        ({'active':True,'fsm':'PLAN_TRAJ','reason':'WAIT_GUIDE'},'PLAN_TRAJ'),
        ({'active':False,'fsm':'WAIT_TRIGGER','reason':'EPIC_UNSAFE_HOLD'},'WAIT_TRIGGER'),
    ):
        page.evaluate("(data) => renderEpic({jobs:[],telemetry:{epic:{fresh:true,data}}})",
                      {**data,'profile':'staircase','fsm_fresh':True})
        expect(page.locator('#epicNativeState')).to_contain_text(f'EPIC FSM {shown}')
        if shown=='FINISH':
            expect(page.locator('#epicState')).to_have_text('EPIC · 탐사 완료')
    page.evaluate("() => renderEpic({jobs:[],telemetry:{epic:{fresh:false,data:{active:true,fsm:'EXEC_TRAJ'}}}})")
    expect(page.locator('#epicState')).to_have_text('EPIC 상태 수신 대기/끊김')
    for surface in (page,phone):
        surface.evaluate("() => renderEpic({jobs:[],telemetry:{epic:{fresh:true,data:{active:true,state:'EXPLORING',reason:'FOLLOW_GUIDE',fsm:'EXEC_TRAJ',progress_m:2.5,path_length_m:12.5,pending_plan:true}}}})")
        expect(surface.locator('#epicProgress')).to_have_text('진행 2.5/12.5 m · 새 궤적 대기')
        assert surface.evaluate('document.documentElement.scrollWidth <= window.innerWidth')
    assert not errors,errors
    print('Desktop/mobile login, mission guard/dialog, process guard, bag start/stop, zcomm exclusivity, shared session state: PASS')
    browser.close()
