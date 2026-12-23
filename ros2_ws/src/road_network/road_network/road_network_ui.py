import os
import sys
import yaml
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from std_srvs.srv import Trigger
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication, QComboBox, QLabel, QMainWindow, QMessageBox, QPushButton, QVBoxLayout, QWidget

TEXT = {
    'title': 'RoadNetWork Controller',
    'select_target': 'Select a Target waypoint',
    'send_goal': 'Send',
    'stop': 'Stop',
    'resume': 'continue',
    'stop_sent': 'Stop command sent',
    'resume_sent': 'Continue command sent',
    'waypoint': 'Waypoint',
    'load_failed': 'Failed to load road network',
    'goal_sent': 'Waypoint sent',
    'service_unavailable': 'Service unavailable',
    'navigator_not_started': 'Road network navigator has not started',
}

def tr(key):
    return TEXT[key]

class RoadNetworkClient(Node):
    def __init__(self):
        super().__init__('road_network_ui', namespace=os.environ.get('ROS_NAMESPACE', ''))
        self.goal_pub = self.create_publisher(Int32, 'request_waypoint', 10)
        self.stop_client = self.create_client(Trigger, 'road_network_navigator/stop')
        self.resume_client = self.create_client(Trigger, 'road_network_navigator/resume')

    def send_goal(self, node_id):
        msg = Int32(); msg.data = int(node_id); self.goal_pub.publish(msg)

    def call(self, client):
        if not client.wait_for_service(timeout_sec=0.3):
            return False
        client.call_async(Trigger.Request())
        return True

class RoadNetworkWindow(QMainWindow):
    def __init__(self, ros):
        super().__init__(); self.ros = ros
        self.setWindowTitle(tr('title')); self.setMinimumWidth(360)
        self.setStyleSheet('QWidget{background:#f6f7f5;color:#263238;font-size:15px} QPushButton{background:#dcefe5;border:0;border-radius:8px;padding:10px} QPushButton:hover{background:#c8e5d4} QComboBox{background:white;border:1px solid #d7dfda;border-radius:7px;padding:9px}')
        root = QWidget(); layout = QVBoxLayout(root); layout.setContentsMargins(24, 24, 24, 24); layout.setSpacing(12)
        layout.addWidget(QLabel(tr('select_target')))
        self.select = QComboBox(); self.status = QLabel()
        self.load_points(); layout.addWidget(self.select)
        send = QPushButton(tr('send_goal')); send.clicked.connect(self.send); layout.addWidget(send)
        stop = QPushButton(tr('stop')); stop.clicked.connect(lambda: self.command(self.ros.stop_client, tr('stop_sent'))); layout.addWidget(stop)
        resume = QPushButton(tr('resume')); resume.clicked.connect(lambda: self.command(self.ros.resume_client, tr('resume_sent'))); layout.addWidget(resume)
        layout.addWidget(self.status); self.setCentralWidget(root)

    def load_points(self):
        path = '/home/ubuntu/ros2_ws/src/road_network/config/road_network.yaml'
        try:
            with open(path, encoding='utf-8') as stream:
                for item in yaml.safe_load(stream).get('waypoints', []):
                    self.select.addItem(f"{tr('waypoint')} {item['id']}", int(item['id']))
        except Exception as exc:
            self.status.setText(f'{tr("load_failed")}: {exc}')

    def send(self):
        if self.select.count() == 0: return
        self.ros.send_goal(self.select.currentData()); self.status.setText(f'{tr("goal_sent")} {self.select.currentData()}')

    def command(self, client, text):
        if self.ros.call(client): self.status.setText(text)
        else: QMessageBox.warning(self, tr('service_unavailable'), tr('navigator_not_started'))

def main():
    rclpy.init(); ros = RoadNetworkClient(); app = QApplication(sys.argv); window = RoadNetworkWindow(ros); window.show()
    timer = QTimer(); timer.timeout.connect(lambda: rclpy.spin_once(ros, timeout_sec=0.0)); timer.start(50)
    code = app.exec_(); ros.destroy_node(); rclpy.shutdown(); sys.exit(code)

if __name__ == '__main__': main()
