"""Run against an isolated inspection_at.launch.py after sourcing the workspace

python3 tests/step_scenario.py
python3 tests/step_scenario.py --cancel dock
python3 tests/step_scenario.py --cancel inspect
python3 tests/step_scenario.py --stations group_b --simulate-missing-in /tmp/records

Use the same records_dir for the missing-image test and the simulator
For --cancel timeout, launch the simulator with inspect_timeout_ms:=1000
"""

import argparse
from pathlib import Path
import time

import rclpy
from action_msgs.msg import GoalStatus
from inspection_interfaces.action import RunStep
from rclpy.action import ActionClient
from std_srvs.srv import Trigger
import yaml


def check(condition, message):
    if not condition:
        raise AssertionError(message)


class Scenario:
    def __init__(self):
        self.node = rclpy.create_node('test_inspection_steps')
        self.client = ActionClient(self.node, RunStep, '/inspection/run_step')
        check(self.client.wait_for_server(timeout_sec=20), "未发现分步巡检")
        self.run_id = ''

    def wait(self, future, timeout=10):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        check(future.done(), "等待响应超时")
        return future.result()

    def trigger(self, name):
        client = self.node.create_client(Trigger, f"/inspection/{name}")
        try:
            check(client.wait_for_service(timeout_sec=5), name)
            return self.wait(client.call_async(Trigger.Request()))
        finally:
            self.node.destroy_client(client)

    def request(self, step, station='', stations=None, run_id=None):
        goal = RunStep.Goal(
            step=step, station=station, stations=stations or [],
            run_id=self.run_id if run_id is None else run_id)
        return self.wait(self.client.send_goal_async(
            goal, feedback_callback=lambda m: print(m.feedback.phase, flush=True)))

    def execute(self, step, station='', stations=None, cancel=False):
        handle = self.request(step, station, stations)
        check(handle.accepted, f"{step} 应被接受")
        future = handle.get_result_async()
        if cancel and cancel != "timeout":
            until = time.monotonic() + 1.5
            while time.monotonic() < until:
                rclpy.spin_once(self.node, timeout_sec=0.1)
            check(not self.request(step, station, stations).accepted, "不应并发执行")
            check(not self.trigger("confirm_stopped").success, "执行中禁止提前释放资源")
            check(self.wait(handle.cancel_goal_async()).goals_canceling, "取消请求被拒")
        response = self.wait(future, timeout=250)
        outcome = response.result
        print(step, station, response.status, outcome, flush=True)
        expected = GoalStatus.STATUS_CANCELED if cancel else GoalStatus.STATUS_SUCCEEDED
        if cancel == "timeout":
            expected = GoalStatus.STATUS_ABORTED
            check("超时" in outcome.message, "未标注超时原因")
        check(response.status == expected and outcome.success != bool(cancel), step)
        check(outcome.stopped and outcome.arm_stowed, "未核实停稳和收臂")
        if step == 'prepare':
            self.run_id = outcome.run_id
        check(self.run_id and outcome.run_id == self.run_id, "跨轮次返回")
        return outcome

    def run(self, stations, cancel, remove):
        check(not self.request('prepare', stations=['unknown']).accepted, "非法站点")
        check(not self.request('prepare', stations=stations * 2).accepted, "重复站点")
        self.execute('prepare', stations=stations)
        check(self.trigger('ready').success, "未就绪")
        check('/mission/run' not in dict(self.node.get_service_names_and_types()), "原生调度仍在运行")
        check(not self.request('home').accepted, "越过站点")
        check(not self.request('dock', stations[0], run_id='expired').accepted, "轮次串用")
        for index, station in enumerate(stations):
            result = self.execute('dock', station, cancel=cancel == 'dock')
            if cancel == 'dock':
                break
            result = self.execute('inspect', station, cancel=cancel)
            if cancel:
                break
            check(result.captured_count == 3 * (index + 1), "每站应有三张照片")
        if not cancel:
            self.execute('home')
            if remove:
                # Simulate missing evidence only within this newly created test run
                lost = next((remove / self.run_id / stations[0]).glob("*.png"))
                lost.rename(lost.with_suffix(".hidden"))
            result = self.execute('finish')
        check(self.trigger('confirm_stopped').success, "已结束的动作应可核实停止")
        manifest = Path(result.manifest)
        doc = yaml.safe_load(manifest.read_text())
        check(manifest.parent.name == self.run_id == doc['run_id'], "清单轮次错误")
        check([row['name'] for row in doc['stations']] == stations, "未执行站点必须入账")
        check(doc['return_home'] == (not cancel), "返航结果错误")
        check(doc['complete'] == result.complete == (not (cancel or remove)), "完整性错误")
        check(len(doc['missing_views']) + result.captured_count == 3 * len(stations), "缺图数错误")
        check(doc["captured_count"] == result.captured_count, "清单拍摄计数错误")
        if remove and not cancel:
            check(len(doc['missing_views']) == 1 and doc["stations"][0]["status"] == "failed",
                  "缺一张证据应返回部分完成")
        if cancel:
            check('abort_reason' in doc, "取消原因缺失")
            check(all(row['status'] == 'not_executed' for row in doc['stations'][1:]), "未执行状态错误")
        for row in doc['stations']:
            for view in row['views']:
                if view['status'] == 'captured':
                    image = manifest.parent / view['image']
                    check(image.is_file() and image.with_suffix('.yaml').is_file(), "图片缺失")
                    check(view['camera']['frame_id'] == 'sim_world' and len(view['joints']) == 6,
                          "相机数据缺失")
        check(not self.request('finish').accepted, "拒绝重复归档")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--stations', nargs='+', default=['group_a', 'group_b'])
    parser.add_argument('--cancel', choices=['dock', 'inspect', 'timeout'],
                        help='timeout 需要通过 inspect_timeout_ms:=1000 启动仿真')
    parser.add_argument('--simulate-missing-in', type=Path)
    args = parser.parse_args()
    rclpy.init()
    try:
        scenario = Scenario()
        try:
            scenario.run(args.stations, args.cancel, args.simulate_missing_in)
        finally:
            scenario.client.destroy()
            scenario.node.destroy_node()
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
