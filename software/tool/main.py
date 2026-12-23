#!/usr/bin/env python3
# encoding: utf-8
# Date:2022/10/20
# Author:aiden
import os
import re
import sys
import socket
import psutil
import platform
from PyQt5.QtCore import Qt, QThread
from PyQt5.QtWidgets import QWidget, QApplication, QMessageBox, QDesktopWidget
if __name__ == '__main__':
    import ui
    import message_main
else:
    from tool import ui
    from tool import message_main

class ResetServiceThread(QThread):
    def __init__(self):
        super(ResetServiceThread,self).__init__()
    
    def run(self):
        os.system('sudo systemctl restart start_app_node.service')

class MainWindow(QWidget, ui.Ui_Form):
    def __init__(self):
        super().__init__()
        self.setupUi(self)
        self.set_window_position()
        self.haved_save = False
        self.reset_service_thread = ResetServiceThread()
        self.message = message_main.Message()
        
        self.pushButton_apply.pressed.connect(lambda: self.button_clicked('apply'))
        self.pushButton_save.pressed.connect(lambda: self.button_clicked('save'))
        self.pushButton_exit.pressed.connect(lambda: self.button_clicked('exit'))
        self.pushButton_apply.setToolTip("restart start_app_node.service")

        self.radioButton_zn.toggled.connect(lambda: self.change_language(self.radioButton_zn))
        self.radioButton_en.toggled.connect(lambda: self.change_language(self.radioButton_en))        
        self.chinese = True

        try:
            if os.environ.get('ASR_LANGUAGE') == 'English':
                self.chinese = False
                self.radioButton_en.setChecked(True)
            else:               
                self.radioButton_zn.setChecked(True)
        except:
            self.radioButton_zn.setChecked(True)	
        
        self.path = os.path.split(os.path.realpath(__file__))[0]
        self.typerc_path = '/home/ubuntu/ros2_ws/.typerc'
        self.language = 'Chinese'
        self.machine = 'MicroROS_Differential'
        self.domain_id = '0'
        self.agent_port = '8888'
        self.version = None
        self.image_date = None
        self.get_typerc()

        machine_list = ['MicroROS_Differential']
        language_list = ['Chinese', 'English']
        self.comboBox_machine.addItems(machine_list)
        self.comboBox_asr.addItems(language_list)
        if self.machine in machine_list:
            self.comboBox_machine.setCurrentIndex(machine_list.index(self.machine))
        if self.language in language_list:
            self.comboBox_asr.setCurrentIndex(language_list.index(self.language))
        self.lineEdit_domain_id.setText(self.domain_id)
        self.lineEdit_agent_port.setText(self.agent_port)

        self.lineEdit_version.setFocusPolicy(Qt.NoFocus)
        self.lineEdit_image_date.setFocusPolicy(Qt.NoFocus)
        
        self.label_platform.setText(self.get_platform())
        self.label_kernel.setText(self.get_kernel())
        self.label_disk.setText(self.get_disk_space())
        self.label_memory.setText(self.get_memory())
        self.label_eth.setText(self.get_ip())
        self.lineEdit_version.setText(self.version)
        self.lineEdit_image_date.setText(self.image_date)
        
    def set_window_position(self):
        # 窗口居中(put the window in the middle)
        qr = self.frameGeometry()
        cp = QDesktopWidget().availableGeometry().center()
        qr.moveCenter(cp)
        self.move(qr.topLeft())

    def change_language(self, name):
        if self.radioButton_zn.isChecked() and name.text() == '中文':
            self.chinese = True
            self.label_asr.setText('语言')
            self.label_domain_id.setText('ROS域ID')
            self.label_machine.setText('机器类型')
            self.label_agent_port.setText('Agent端口')
            self.label_version.setText('版本号')
            self.label_image_date.setText('镜像日期')
            self.label_platform1.setText('操作系统')
            self.label_kernel1.setText('内核版本')
            self.label_disk1.setText('磁盘容量')
            self.label_memory1.setText('内存占用')
            self.label_eth1.setText('IP地址')
            self.pushButton_save.setText('保存')
            self.pushButton_apply.setText('生效')
            self.pushButton_exit.setText('退出')
            self.label_eth.setText(self.get_ip())
        elif self.radioButton_en.isChecked() and name.text() == 'English':
            self.chinese = False
            self.label_asr.setText('Language')
            self.label_domain_id.setText('ROS Domain ID')
            self.label_machine.setText('Machine')
            self.label_agent_port.setText('Agent Port')
            self.label_version.setText('Version')
            self.label_image_date.setText('Image Date')
            self.label_platform1.setText('Operating System')
            self.label_kernel1.setText('Kernel Version')
            self.label_disk1.setText('Disk Capacity')
            self.label_memory1.setText('Memory')
            self.label_eth1.setText('IP Address')
            self.pushButton_save.setText('Save')
            self.pushButton_apply.setText('Apply')
            self.pushButton_exit.setText('Quit')
            self.label_eth.setText(self.get_ip())

    # 弹窗提示函数(window prompt window)
    def message_from(self, string):
        try:
            QMessageBox.about(self, '', string)
        except:
            pass
    
    # 窗口退出(exit the window)
    def closeEvent(self, e):    
        result = QMessageBox.question(self,
                                    "Prompt box",
                                    "quit?",
                                    QMessageBox.Yes | QMessageBox.No,
                                    QMessageBox.No)
        if result == QMessageBox.Yes:
            # 退出前先把节点退出(exit the node before closing the program)
            QWidget.closeEvent(self, e)
        else:
            e.ignore()

    def get_platform(self):

        with open("/etc/os-release") as f:
            content = f.readlines()

        content = [x.strip().split('=') for x in content]
        os_info = {x[0]:x[1].strip('\"') for x in content if len(x)==2}
        return '{} {}+ ROS2 {}'.format(os_info['NAME'], os_info['VERSION'].replace('(', ' ').replace(')', ' '), 'Humble')
    
    def get_kernel(self):
        result = platform.uname()
        return '{}_{}_{}'.format(result.system, result.release, result.machine)

    def get_memory(self):
        mem = psutil.virtual_memory()
        mem_total = round(mem.total / 1024 / 1024 / 1024, 2)
        mem_free = round(mem.available / 1024 / 1024 / 1024, 2)

        return 'Total:{}G  Free:{}G'.format(mem_total, mem_free)

    def get_disk_space(self):
        disk = psutil.disk_usage('/')
        disk_total = round(disk.total / 1024/ 1024 / 1024, 2)
        disk_free = round(disk.free / 1024 / 1024 / 1024, 2)

        return 'Total:{}G  Free:{}G'.format(disk_total, disk_free)
    
    def get_ip(self):
        info = psutil.net_if_addrs()
        if 'ens33' not in info:
            if self.chinese:
                return '未检测到网卡 ens33'
            return 'Network interface ens33 not detected'

        for addr in info['ens33']:
            if addr.family == socket.AF_INET and addr.address and addr.address != '127.0.0.1' and addr.netmask is not None:
                return addr.address

        if self.chinese:
            return '未连接网络'
        return 'Not connected to network'

    def _export_value(self, data, name, default=''):
        m = re.search(r'export\s+%s=(.*)' % re.escape(name), data)
        if not m:
            return default
        return m.group(1).strip().strip('"').strip("'").replace('\n', '')

    def get_typerc(self):
        with open(self.typerc_path, "r") as f:
            data = f.read()
        version_raw = self._export_value(data, 'VERSION', '|V1.0.0| |')
        parts = [p for p in version_raw.split('|') if p]
        self.version = parts[0] if parts else version_raw
        self.image_date = parts[1] if len(parts) >= 2 else ''
        self.language = self._export_value(data, 'ASR_LANGUAGE', 'Chinese')
        self.machine = self._export_value(data, 'MACHINE_TYPE', 'MicroROS_Differential')
        self.domain_id = self._export_value(data, 'ROS_DOMAIN_ID', '0')
        self.agent_port = self._export_value(data, 'MICROROS_AGENT_PORT', '8888')
    
    def _replace_export(self, data, name, value):
        pattern = r'export\s+%s=.*' % re.escape(name)
        repl = 'export %s=%s' % (name, value)
        if re.search(pattern, data):
            return re.sub(pattern, repl, data, count=1)
        return data.rstrip() + '\n' + repl + '\n'

    def set_typerc(self):
        machine = self.comboBox_machine.currentText().strip()
        language = self.comboBox_asr.currentText().strip()
        domain_id = self.lineEdit_domain_id.text().strip()
        agent_port = self.lineEdit_agent_port.text().strip()
        if not domain_id.isdigit():
            domain_id = self.domain_id
        if not agent_port.isdigit():
            agent_port = self.agent_port

        with open(self.typerc_path, "r") as f:
            data = f.read()
        data = self._replace_export(data, 'MACHINE_TYPE', machine)
        data = self._replace_export(data, 'ASR_LANGUAGE', language)
        data = self._replace_export(data, 'ROS_DOMAIN_ID', domain_id)
        data = self._replace_export(data, 'MICROROS_AGENT_PORT', agent_port)
        with open(self.typerc_path, "w") as f:
            f.write(data)

        self.machine = machine
        self.language = language
        self.domain_id = domain_id
        self.agent_port = agent_port

    def button_clicked(self, name):
        if name == 'save':
            self.set_typerc()
            self.haved_save = True
            if self.chinese:
                self.message.tips("保存成功", 500)
            else:
                self.message.tips("Save Success", 500)
        elif name == 'apply':
            if not self.haved_save:
                self.set_typerc()
                self.haved_save = False 
            self.reset_service_thread.start()
            if self.chinese:
                self.message.tips("正在重启服务...", 15000)
            else:
                self.message.tips("Restart Service...", 15000)
        elif name == 'exit':
            sys.exit(0)

if __name__ == "__main__":
    app = QApplication(sys.argv)
    myshow = MainWindow()
    myshow.show()
    sys.exit(app.exec_())
