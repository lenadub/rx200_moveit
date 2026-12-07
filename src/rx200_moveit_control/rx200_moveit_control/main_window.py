import math
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String
from rcl_interfaces.msg import Log
from sensor_msgs.msg import Image
from rclpy.qos import QoSProfile, ReliabilityPolicy

from PyQt5.QtCore import QObject, QTimer, pyqtSignal, Qt, QRegularExpression
from PyQt5.QtGui import QPixmap, QRegularExpressionValidator, QImage
from PyQt5.QtWidgets import (QApplication, QDoubleSpinBox, QFrame, QLineEdit, QGroupBox, QHBoxLayout, QLabel, QMainWindow, QPlainTextEdit, QPushButton, QSizePolicy, QVBoxLayout, QWidget)

'''
GUI - Kayla (Kian) Curran Mahon
kian.curranmahon.2023@mumail.ie
22367856

EE656 Group 2
'''

BLOCKINGTIME =10000 #block inputs for 10 seconds after sending command.

# movement limits (in meteres)
# REMINDER TO TUNE AND TEST BEFORE USING THIS WITH THE ROBOT !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
AXIS_MIN, AXIS_MAX = -0.5, 0.5
Z_MIN, Z_MAX = 0.0, 0.4  # z is base
SHOULDER_Z = 0.10      # base to shoulder
MIN_REACH = 0.27       # not too close
MAX_REACH = 0.55      # or too far
MIN_SEPARATION = 0.05 # smallest movement between pick and place.

# node topics
# near your other constants
USER_INPUTS_TOPIC = 'user_inputs'
STACK_ORDER_TOPIC = 'stack_order'
ROBOT_STATUS_TOPIC = 'robot_status'
ACTION_CLIENT_TOPIC = 'action_client'  
LOG_LEVELS = {Log.DEBUG: 'DEBUG', Log.INFO: 'INFO', Log.WARN: 'WARN', Log.ERROR: 'ERROR', Log.FATAL: 'FATAL'}
CAMERA_TOPIC = '/camera/camera/color/image_raw'
CAMERA_MAX_FRAMES = 15 # low for perfomance reasons

CONNECTIONS = {
    'user_inputs': USER_INPUTS_TOPIC,
    'stack_order': STACK_ORDER_TOPIC,
    'robot_status': ROBOT_STATUS_TOPIC,
    'action_client': ACTION_CLIENT_TOPIC,
}

# cube colours 
CUBE_COLOURS = ('red', 'yellow', 'blue')
COLOUR_LETTERS =  {'r': 'red', 'y': 'yellow', 'b': 'blue'}
DEMO_STACK_ORDER = ['bLue', 'yellow', 'red']


class StatusBridge(QObject): # link between ros threads and gui
    status = pyqtSignal(str)
    camera_frame = pyqtSignal(QImage)
    
class GuiNode(Node):
    def __init__(self, on_status, on_camera_frame):
        super().__init__('rx200_gui')
        self.on_status = on_status
        self.pub = self.create_publisher(Float32MultiArray, USER_INPUTS_TOPIC, 10)
        self.on_camera_frame = on_camera_frame
        self.last_frame_time = 0.0
        self.create_subscription(String, 'gui_status', self.status_callback, 10)
        self.stackPub = self.create_publisher(String, 'stack_order', 10)
        self.create_subscription(Log, '/rosout', self.rosout_callback, 100)
        camera_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, CAMERA_TOPIC, self.image_callback, camera_qos)

        
    def status_callback(self, msg):
        self.on_status(msg.data)
    
    def rosout_callback(self, msg): # output terminal logs into the log bpx, currently only action node
        if msg.name == ACTION_CLIENT_TOPIC:
            level = LOG_LEVELS.get(msg.level, str(msg.level))
            self.on_status(f'[{level}] [{msg.name}]: {msg.msg}')
        
    def send_point_data(self,pick,place):
        msg = Float32MultiArray()
        # send points in same order as input manager defines
        msg.data = [float(pick[0]), float(pick[1]), float(pick[2]), float(place[0]), float(place[1]), float(place[2])]
        self.pub.publish(msg)
        
    def subscriber_count(self, topic):
        return self.count_subscribers(topic)
    
    def image_callback(self, msg):
        now = time.monotonic()
        if now - self.last_frame_time < 1.0 / CAMERA_MAX_FRAMES:
            return
        self.last_frame_time = now
        # possible image formats that can come through the topic
        formats = {'rgb8': QImage.Format_RGB888, 'bgr8': QImage.Format_RGB888, 'mono8': QImage.Format_Grayscale8, 'rgba8': QImage.Format_RGBA8888}
        fmt = formats.get(msg.encoding)
        if fmt is None:
            return # no image to render
        image = QImage(bytes(msg.data), msg.width, msg.height, msg.step, fmt)
        image = image.rgbSwapped() if msg.encoding == 'bgr8' else image.copy() 
        self.on_camera_frame(image)
        
class AxisRow(QWidget):  # label and numbered box for one axis, handle updates
    changed = pyqtSignal() # update

    def __init__(self, label_text, lo, hi): # lo, hi are axix limits
        super().__init__()
        label = QLabel(label_text)
        label.setMinimumWidth(30)

        self.spin = QDoubleSpinBox()
        self.spin.setRange(lo, hi)
        self.spin.setDecimals(3)
        self.spin.setSingleStep(0.01)
        self.spin.setSuffix(' m')
        self.spin.setKeyboardTracking(False)  # only fire on Enter / focus loss

        self.spin.setFixedWidth(120)    # pick/place is a fixed width
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.addWidget(label)
        row.addWidget(self.spin)
        row.addStretch() 

        self.spin.valueChanged.connect(self._on_spin)

    def _on_spin(self, metres): 
        self.changed.emit()

    def value(self):
        return self.spin.value()


class PointGroup(QGroupBox): # x,y,z point management
    changed = pyqtSignal() 

    def __init__(self, title):
        super().__init__(title)
        self.x_row = AxisRow('x', AXIS_MIN, AXIS_MAX)
        self.y_row = AxisRow('y', AXIS_MIN, AXIS_MAX)
        self.z_row = AxisRow('z', Z_MIN, Z_MAX)
        layout = QHBoxLayout(self)
        layout.addWidget(self.x_row)
        layout.addWidget(self.y_row)
        layout.addWidget(self.z_row)
        self.x_row.changed.connect(self.changed)
        self.y_row.changed.connect(self.changed)
        self.z_row.changed.connect(self.changed)

    def point(self):
        return (self.x_row.value(), self.y_row.value(), self.z_row.value())


def check_point(name, x, y, z): # check points are valid before moving, return error
    r = math.hypot(x, y) # horizontal distance from base
    reach = math.sqrt(r ** 2 + (z - SHOULDER_Z) ** 2) # straight line distance from shoulder
    if reach > MAX_REACH:
        return f'{name} is out of reach ({reach:.2f} m from shoulder, max {MAX_REACH:.2f} m)'
    if r < MIN_REACH:
        return f'{name} is too close to the base ({r:.2f} m, min {MIN_REACH:.2f} m)'
    return None

class RobotConnectionIndicator(QLabel): #robot status indicator and text for subscriber counts
    def __init__(self,name):
        super().__init__()
        self.name = name
        self.set_count(0)
 
    def set_count(self, n):
        colour = "green" if n > 0 else 'red'
        text = f'{n} subscriber(s)' if n > 0 else 'No subscribers'
        self.setText(f'<span style="color:{colour};">&#9679;</span> {self.name}: {text}')

class StackButtons(QGroupBox): # buttons for stacking/unstacking blocks
    stackBlocksClicked = pyqtSignal(list)
    #unstackBlocksClicked = pyqtSignal()
    demoStackBlocksClicked = pyqtSignal()
    
    def __init__(self):
        super().__init__('Block Stacking (A2)')
        layout = QVBoxLayout(self)
        
        #unstack blocks
        #self.unstackButton = QPushButton('Unstack blocks')
        #layout.addWidget(self.unstackButton)
        
        # demo sequence 
        self.demoButton = QPushButton('Demo sequence (BYR)')
        layout.addWidget(self.demoButton)
        
        # stack in given order
        stack_row=QHBoxLayout()
        self.order_input = QLineEdit()
        self.order_input.setPlaceholderText('Enter stack order (e.g. RYB)')
        self.order_input.setMaxLength(3) # max 3 letters, one per cube
        order_regex = QRegularExpression(r'^(?:([RYB])(?!.*\1)){0,3}$', QRegularExpression.CaseInsensitiveOption)
        self.order_input.setValidator(QRegularExpressionValidator(order_regex, self))
        self.stackButton = QPushButton('Stack blocks')
        stack_row.addWidget(self.order_input,1)
        stack_row.addWidget(self.stackButton)
        layout.addLayout(stack_row)
        
        #block inputs on button click
        self.unlockTimer = QTimer(self)
        self.unlockTimer.setSingleShot(True)
        self.unlockTimer.timeout.connect(lambda: self.set_busy(False))
        
        # buttons connected to handlers
        self.stackButton.clicked.connect(self.on_stack)
        #self.unstackButton.clicked.connect(self.on_unstack)
        self.demoButton.clicked.connect(self.on_demo)
        
    def on_stack(self):
        order = [c for c in self.order_input.text() if c.isalpha()] # ignore comas
        if order:
            self.lock()
        self.stackBlocksClicked.emit(order)
        
    #def on_unstack(self):
        #self.lock()
        #self.unstackBlocksClicked.emit()
        
    def on_demo(self):
        self.lock()
        self.demoStackBlocksClicked.emit()
        
    def lock(self):
        self.set_busy(True)
        self.unlockTimer.start(BLOCKINGTIME)  # block inputs for 10 seconds
        
    def set_busy(self, busy): # part of the blocking function, dont allow inputs as it is busy
        #for b in [self.stackButton, self.unstackButton, self.demoButton]:
        for b in [self.stackButton, self.demoButton]:
            b.setEnabled(not busy)
        if not busy:
            self.unlockTimer.stop()  
        
        

class MainWindow(QMainWindow):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.setWindowTitle('RX200 EAI Project - Group 2')
        self.resize(1200, 800)

        central = QWidget() # define main layout
        self.setCentralWidget(central)
        self.main_layout = QVBoxLayout(central)
        
        # title above content
        contentTitle =  QLabel('RX200 EAI Project - Group 2')
        contentTitle.setAlignment(Qt.AlignCenter)
        contentTitle.setStyleSheet('font-size: 24px; font-weight: bold; padding: 5px 0 5px 0;')
        self.main_layout.addWidget(contentTitle)
        # subtitle / instructions
        contentSubtitle = QLabel('Use either pick/place points OR block stacking. Cannot use both at the same time. Input in one locks the other.')
        contentSubtitle.setAlignment(Qt.AlignCenter)
        contentSubtitle.setStyleSheet('font-size: 16px; font-weight: normal; padding: 5px 0 5px 0;')
        self.main_layout.addWidget(contentSubtitle)

        #divider line
        divider = QFrame()
        divider.setFrameShape(QFrame.HLine)
        divider.setFixedHeight(1)
        divider.setStyleSheet('background-color: #000000;')
        self.main_layout.addWidget(divider)

        # controls side by side
        controlContentRow = QHBoxLayout()
        self.main_layout.addLayout(controlContentRow)
        
        #left column for pick/place points
        self.pick = PointGroup('Pick point')
        self.place = PointGroup('Place point')
        pointRow = QVBoxLayout()
        pointRow.addWidget(self.pick)  
        pointRow.addWidget(self.place)
        controlContentRow.addLayout(pointRow)
        
        # divider
        vDivider = QFrame()
        vDivider.setFrameShape(QFrame.VLine)
        vDivider.setFixedWidth(1)   
        vDivider.setStyleSheet('background-color: #000000;')
        controlContentRow.addWidget(vDivider)
        
        #right colum stack
        self.tasks = StackButtons()
        controlContentRow.addWidget(self.tasks, 1)

        self.validation_label = QLabel()
        self.main_layout.addWidget(self.validation_label)

        # log and camera
        self.camearLabel = QLabel(' No Camera feed')
        self.camearLabel.setAlignment(Qt.AlignCenter)
        self.camearLabel.setMinimumSize(320,240)
        self.camearLabel.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored) # dont change size to fit image
        camera_group = QGroupBox('Camera')
        QVBoxLayout(camera_group).addWidget(self.camearLabel)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        
        # pair up camera and log together
        logCameraRow = QHBoxLayout()
        logCameraRow.addWidget(self.log, 1)
        logCameraRow.addWidget(camera_group, 1)
        self.main_layout.addLayout(logCameraRow, 1)

        self.send_button = QPushButton('Send to robot')
        self.send_button.clicked.connect(self.on_send)
        self.main_layout.addWidget(self.send_button)
        
        # status bar on bottom
        statusBar = self.statusBar()
        statusBar.setSizeGripEnabled(False)
        
        self.validation_label = QLabel()
        self.validation_label.setToolTip('')
 
        statusBar_row = QWidget()
        row = QHBoxLayout(statusBar_row)
        row.setContentsMargins(6, 0, 6, 0)
        row.addWidget(self.validation_label, 1)
        row.setSpacing(16)

        self.indicators = []   # (topic, indicator) pairs
        for label, topic in CONNECTIONS.items():
            indicator = RobotConnectionIndicator(label)
            row.addWidget(indicator)
            self.indicators.append((topic, indicator))   
            
        statusBar.addPermanentWidget(statusBar_row, 1)         

        # connection refresh timer
        self.conn_timer = QTimer(self)
        self.conn_timer.timeout.connect(self.update_connection)
        self.conn_timer.start(500)
        
        # pickplace point locking timer
        self.point_lock_timer = QTimer(self)
        self.point_lock_timer.timeout.connect(lambda: self.set_points_busy(False))
        self.point_lock_timer.setSingleShot(True)
 
        self.pick.changed.connect(self.update_validation)
        self.place.changed.connect(self.update_validation)

        self.update_validation()
        self.update_connection()

        # robot connection status
        self.conn_label = QLabel()
        self.statusBar().addPermanentWidget(self.conn_label)
        self.conn_timer = QTimer(self)
        self.conn_timer.timeout.connect(self.update_connection)
        self.conn_timer.start(500)

        self.pick.changed.connect(self.update_validation)
        self.place.changed.connect(self.update_validation)

        self.update_validation()
        self.update_connection()
        
        self.pick.changed.connect(self.tasks.lock)
        self.place.changed.connect(self.tasks.lock)
        
        # button handlers
        self.tasks.stackBlocksClicked.connect(self.on_stack)
        #self.tasks.unstackBlocksClicked.connect(self.on_unstack)
        self.tasks.demoStackBlocksClicked.connect(self.on_demo)

    def find_error(self): # check if there are errors on pick/place points
        pick, place = self.pick.point(), self.place.point()
        error = check_point('Pick', *pick) or check_point('Place', *place)
        if error:
            return error
        if math.dist(pick, place) < MIN_SEPARATION:
            return 'Pick and place points are the same'   
        return None

    def update_validation(self): # text and colour for found errors
        error = self.find_error()
        if error:
            self.validation_label.setText(error)
            self.validation_label.setStyleSheet('color: #c0392b;')
        else:
            self.validation_label.setText('Ready to send')
            self.validation_label.setStyleSheet('color: #27ae60;')
        self.send_button.setEnabled(error is None)

    def update_connection(self): # display topic subscribers
        for topic, indicator in self.indicators:
          indicator.set_count(self.node.subscriber_count(topic))
          
    def set_points_busy(self, busy): # block pick/place inputs
        #disable both at once 
        self.pick.setEnabled(not busy)
        self.place.setEnabled(not busy)
        if busy:
            self.send_button.setEnabled(False)
            self.point_lock_timer.start(BLOCKINGTIME) 
        else:
            self.update_validation()  # re-enable send button if no errors
          
    def on_gui_status(self, text): # render status msgs
        self.log.appendPlainText(text)
        self.statusBar().showMessage(text, 5000)
        
    def on_camera_frame(self, image): # for each camera frame
        pixmap = QPixmap.fromImage(image).scaled(self.camearLabel.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation) # generate the frame, scale it to fit
        self.camearLabel.setPixmap(pixmap)

    def on_send(self): # action for send button to send point data
        if self.find_error():  # second sanity check, re-check points,
            return
        self.set_points_busy(True)
         
        pick, place = self.pick.point(), self.place.point()
        self.node.send_point_data(pick, place) # name must match the GuiNode method
        msg = (f'Sent pick ({pick[0]:.3f}, {pick[1]:.3f}, {pick[2]:.3f}) -> '
               f'place ({place[0]:.3f}, {place[1]:.3f}, {place[2]:.3f})')
        print(msg)
        self.statusBar().showMessage(msg, 5000)
        
    def on_stack(self, order):
        if not order:
            self.on_gui_status('No stack order provided')
            return
        if any(c.lower() not in COLOUR_LETTERS for c in order): # technically not needed anymore, but extra checks are good
                self.on_gui_status('Invalid stack order. Use R(red), Y(yellow), B(blue) ') # only accept valid inputs
                self.tasks.set_busy(False)
                return
        self.set_points_busy(True)  
        self.send_command('stack', order)


    #def on_unstack(self):
     #   self.set_points_busy(True) 
      #  self.send_command('unstack')

    def on_demo(self):
        self.set_points_busy(True) 
        self.send_command('demo')
        
    # send the stack command to the action client, in the correct format
    def send_command(self, command, order=None):
        msg = String()
        if command == 'stack':
            msg.data = ' '.join(COLOUR_LETTERS[c.lower()] for c in order)
        elif command == 'demo':
            msg.data = ' '.join(DEMO_STACK_ORDER)
        elif command == 'unstack':
            msg.data = 'Unstacking Blocks'
        else:
            msg.data = ''
        self.node.stackPub.publish(msg)
        self.on_gui_status(f'Command: {command} | Order: {msg.data}') # publish sent command to gui log box.



def main():
    rclpy.init()
    app = QApplication(sys.argv)
    app.setStyleSheet('''
        QGroupBox {
            font-weight: bold;
            padding: 25px 0 25px 0;
            font-size: 20px;
        }
        QGroupBox::title {
            subcontrol-origin: margin;
            subcontrol-position: top center;
        }
    ''')

    bridge = StatusBridge()
    node = GuiNode(bridge.status.emit, bridge.camera_frame.emit)

    # spin ROS in a background thread so it doesn't block the Qt event loop
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    window = MainWindow(node)
    bridge.status.connect(window.on_gui_status)
    bridge.camera_frame.connect(window.on_camera_frame)
    window.show()
    code = app.exec_()

    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
    

'''
resources used (actionclient log in gui log and camera visualisaion):
https://doc.qt.io/archives/qt-5.15/qimage.html
https://doc.qt.io/archives/qt-5.15/threads-qobject.html
https://docs.ros.org/en/humble/Tutorials/Demos/Quality-of-Service.html
https://looper-robotics.com/blog/ros-2-camera-frames-map-odom-base-link/
https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html
https://docs.ros.org/en/humble/Concepts/Intermediate/About-Logging.html
'''