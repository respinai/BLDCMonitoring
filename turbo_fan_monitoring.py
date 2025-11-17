import serial
import numpy as np
import sys
from PyQt5.QtWidgets import QApplication, QMainWindow, QVBoxLayout, QHBoxLayout, QWidget, QLabel, QLineEdit, QPushButton, QStyleFactory, QSlider, QComboBox
from PyQt5.QtWidgets import QSpacerItem, QSizePolicy

from PyQt5.QtCore import QThread, pyqtSignal, QTimer
from PyQt5.QtGui import QIcon, QFont
import pyqtgraph as pg
import time
from PyQt5.QtGui import QColor
from PyQt5.QtCore import Qt
import matplotlib.pyplot as plt
from qtrangeslider import QRangeSlider


class SerialThread(QThread):
    data_received = pyqtSignal(tuple)

    def __init__(self, port, baud_rate, start_sequence, packet_length):
        super().__init__()
        self.ser = serial.Serial(port, baud_rate, timeout=1)
        self.start_sequence = start_sequence
        self.packet_length = packet_length

    def run(self):
        while True:
            packet = self.read_packet()
            if packet:
                # 3,4 p01,
                lsb1, msb1 = packet[3], packet[4] # Counter
                lsb2, msb2 = packet[5], packet[6] # Flow
                lsb3, msb3 = packet[7], packet[8] # Valve PWM
                lsb4, msb4 = packet[9], packet[10] # SPEED
                lsb5, msb5 = packet[11], packet[12] # Pressure
                lsb6, msb6 = packet[13], packet[14] # Current
                lsb7, msb7 = packet[15], packet[16] #p06
                lsb8, msb8 = packet[17], packet[18]
                lsb9, msb9 = packet[19], packet[20]
                lsb10, msb10 = packet[21], packet[22]
                lsb11, msb11 = packet[23], packet[24]
                value1 = self.convert_to_data(lsb1,msb1,True,True)
                value2 = self.convert_to_data(lsb2,msb2,True,True)
                value3 = self.convert_to_data(lsb3,msb3,True,True)
                value4 = self.convert_to_data(lsb4,msb4,False,True)
                value5 = self.convert_to_data(lsb5,msb5,True,True)
                value6 = self.convert_to_data(lsb6,msb6,True,True)
                value7 = self.convert_to_data(lsb7,msb7,True,True)
                value8 = self.convert_to_data(lsb8,msb8,True,True)
                value9 = self.convert_to_data(lsb9,msb9,True,True)
                value10 = self.convert_to_data(lsb10,msb10,True,True)
                value11 = self.convert_to_data(lsb11,msb11,True,True)


                self.data_received.emit((value1, value2, value3, value4, value5, value6, value7, value8, value9, value10))
    def convert_to_data(self,lsb,msb,IsSigned,IsFloat):
        value = (msb << 8) | lsb
        if IsSigned:
            if value >= 32768: value -= 65536
        if IsFloat:
            value = value/100
            return value

    def read_packet(self):
        start_sequence_len = len(self.start_sequence)
        buffer = bytearray()

        while True:
            byte = self.ser.read(1)
            if not byte:
                continue
            # TODO: a random todo
            buffer.append(byte[0])
            if len(buffer) > start_sequence_len:
                buffer.pop(0)

            if buffer == self.start_sequence:
                remaining_bytes = self.ser.read(self.packet_length - start_sequence_len)
                if len(remaining_bytes) == self.packet_length - start_sequence_len:
                    return self.start_sequence + remaining_bytes
                else:
                    buffer.clear()

class SerialPlotter(QMainWindow):
    def __init__(self, port, baud_rate, start_sequence, packet_length, time_interval):
        super().__init__()
        self.setWindowTitle("Serial Packet Sender and Plotter")
        self.setGeometry(100, 100, 1400, 800)
        self.setWindowIcon(QIcon('icon.png'))  # Set your own icon here

        self.start_sequence = start_sequence
        self.packet_length = packet_length
        self.time_interval = time_interval

        # self.listtoplot = ["Exh Pre", "Inh Pre", "Air Flow", "O2 Flow", "Proxy Flow","Exh PWM", "Air PWM", "Inh Flag", "Flow Setpoint", "Flow Flag"]
        self.listtoplot = ["Pressure", "Flow", "Speed", "Valve PWM", "Current"]
        # Dictionary to map string names to arrays
        self.AirFlow = []
        self.O2Flow = []
        self.ProxyFlow = []
        self.ExhPressure = []
        self.InhPressure = []
        self.Fan_Speed = []
        self.Valve_PWM = []
        self.InhFlag = []
        self.dataPlot1 = []
        self.inhFlagRealtime = []
        self.flowSetpoint = []
        self.flowFlag = []
        self.airPWM = []


        self.Flowylim = [-4,90]
        self.Pressureylim = [-2,75]
        self.Fan_Speedylim = [-1,50000]
        self.Valve_PWMylim = [-1,6000]
        self.Valve_currylim = [-1, 3.5]
        self.Flagylim = [-1,1.5]


        self.data_queue = []
        self.value_all = []
        self.paused = False
        self.points = []
        self.last_toggle_time = 0
        self.debounce_time = 1.5
        self.smoothing_window_size = 18
        self.auto_scale_on = True
        self.auto_range_smoothing = 0.25  # controls how fast auto ranges react
        self.reset_auto_range_state()
        self.values1 = []
        self.values2 = []
        self.values3 = []
        self.values4 = []
        self.values5 = []
        self.values6 = []
        self.curve_label = "curve1"
        self.defaultTimePlot = 2
        self.time_of_plot = int(self.defaultTimePlot / self.time_interval)  # maximum length of x-axis in plotting
        self.lenslider = 20

        self.packet = bytearray([0xAA, 0x0D, 0xA1, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D])
        self.sending_vars = ["KP_Speed", "KI_Speed", "Set_Speed", "KP_Flow", "KI_Flow", "Set_Flow", "Control_Mode"]
        self.sending_vars_default = [int(0.1 * 100), int(0.55 * 100), 0, 8, 230, 0, 1]

        self.init_ui()

        self.serial_thread = SerialThread(port, baud_rate, start_sequence, packet_length)
        self.serial_thread.data_received.connect(self.handle_data)
        self.serial_thread.start()

        # self.sending_thread = QThread()
        # self.sending_thread.run = self.send_packet
        # self.sending_thread.start()

    def init_ui(self):
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        layout = QVBoxLayout(central_widget)
        laypltset = QHBoxLayout()
        label = QLabel("Plot Setting")
        label.setFont(QFont('Times New Roman', 14, QFont.Bold))
        label.setStyleSheet("color: white;")
        laypltset.addWidget(label)


        #pause bottom
        self.pause_button  = QPushButton("Pause")
        self.pause_button.setFont(QFont('Times New Roman', 14, QFont.Bold))
        self.pause_button.setStyleSheet("""  
                    QPushButton {  
                        background-color: #F44336; /* Red */  
                        color: white;               /* Text color */  
                        border: none;               /* No border */  
                        padding: 10px;              /* Padding */  
                        border-radius: 5px;         /* Rounded corners */  
                    }  
                    QPushButton:pressed {  
                        background-color: #D32F2F;  /* Darker red on press */  
                    }  
                """)
        self.pause_button.clicked.connect(self.toggle_pause)

        # Add the button to the layout
        laypltset.addWidget(self.pause_button)


        # layout.setAlignment(label, Qt.AlignCenter)

        self.button_auto_scale = QPushButton("Auto Scale On")
        self.button_auto_scale.setFont(QFont('Times New Roman', 14, QFont.Bold))
        self.button_auto_scale.setStyleSheet("""  
            QPushButton {  
                background-color: #4CAF50; /* Green */  
                color: white;               /* Text color */  
                border: none;               /* No border */  
                padding: 10px;              /* Padding */  
                border-radius: 5px;         /* Rounded corners */  
            }  
            QPushButton:pressed {  
                background-color: #45A049;  /* Darker green on press */  
            }  
        """)
        self.button_auto_scale.clicked.connect(self.toggle_scale)

        # Add the button to the layout
        laypltset.addWidget(self.button_auto_scale)
        number_layout = QHBoxLayout()
        # Create a slider
        self.slideXaxis = QSlider(Qt.Horizontal)
        self.slideXaxis.setMinimum(0)
        self.slideXaxis.setMaximum(40)
        self.slideXaxis.setValue(self.defaultTimePlot)  # Default value
        self.slideXaxis.setTickPosition(QSlider.TicksBelow)
        self.slideXaxis.setTickInterval(1)
        self.slideXaxis.setFixedHeight(30)

        # Create a label to display the slider value
        self.slidelabel = QLabel("X scale")
        self.slidelabel.setAlignment(Qt.AlignCenter)
        # Connect the slider's value change to the update function
        self.slideXaxis.valueChanged.connect(self.xdurationset)
        number_label = QLabel("1")
        number_label.setFixedWidth(10)
        # number_label = QLabel("1").setFixedWidth(100)
        # number_label.setAlignment(Qt.AlignLeft)
        number_layout.addWidget(number_label)
        l1 = [10,20,30,40]
        for i in l1:  # Adjust the range as needed
            number_label = QLabel(str(i))
            number_label.setAlignment(Qt.AlignRight)
            number_layout.addWidget(number_label)

            # Combine slider and its labels into a single layout
        slider_layout = QVBoxLayout()
        slider_layout.addWidget(self.slideXaxis)
        slider_layout.addLayout(number_layout)

        laypltset.addWidget(self.slidelabel)
        laypltset.addLayout(slider_layout)

        layout.addLayout(laypltset)
        # Create plot
        self.plotbox = QHBoxLayout()
        self.chooseplot = QVBoxLayout()
        # self.chooseplot.addSpacerItem(QSpacerItem(20, 40, QSizePolicy.Minimum, QSizePolicy.Expanding))

        self.combo_box1 = QComboBox()
        self.combo_box1.setFixedSize(70, 25)
        self.combo_box1.addItems(self.listtoplot)
        self.combo_box1.setCurrentIndex(0)

        self.combo_box1.setStyleSheet("QComboBox { font-size: 10px; background-color: black; color: white;}")
        self.chooseplot.addWidget(self.combo_box1)

        # Add a vertical spacer after the first combo box
        self.chooseplot.addSpacerItem(QSpacerItem(20, 40, QSizePolicy.Minimum, QSizePolicy.Expanding))

        self.combo_box2 = QComboBox()
        self.combo_box2.addItems(self.listtoplot)
        self.combo_box2.setCurrentIndex(1)
        self.combo_box2.setFixedSize(70, 25)
        self.combo_box2.setStyleSheet("QComboBox { font-size: 10px; background-color: black; color: white;}")
        self.chooseplot.addWidget(self.combo_box2)

        self.chooseplot.addSpacerItem(QSpacerItem(20, 40, QSizePolicy.Minimum, QSizePolicy.Expanding))

        self.combo_box3 = QComboBox()
        self.combo_box3.addItems(self.listtoplot)
        self.combo_box3.setCurrentIndex(1)
        self.combo_box3.setFixedSize(70, 25)
        self.combo_box3.setStyleSheet("QComboBox { font-size: 10px; background-color: black; color: white;}")
        self.chooseplot.addWidget(self.combo_box3)

        self.chooseplot.addSpacerItem(QSpacerItem(20, 40, QSizePolicy.Minimum, QSizePolicy.Expanding))

        self.plotbox.addLayout(self.chooseplot)
        self.plot_widget = pg.GraphicsLayoutWidget()
        self.plot_widget.setAlignment(Qt.AlignCenter)
        self.plotbox.addWidget(self.plot_widget)


        # self.plot_widget.mousePressEvent.connect(self.mouse_click_event)


        # self.plot_widget.scene().sigMouseClicked.connect(self.mouse_click_event)
        # self.plot1 = self.plot_widget.addPlot(row=0, col=0, title="Flow (litr per min)")
        # self.plot2 = self.plot_widget.addPlot(row=1, col=0, title="Valve command (%)")
        # self.plot2 = self.plot_widget.addPlot(row=1, col=0, title="Pressure (CmH2O)")
        # self.plot3 = self.plot_widget.addPlot(row=2, col=0, title="Speed (RPM)")

        self.plot1 = self.plot_widget.addPlot(row=0, col=0)
        self.plot2 = self.plot_widget.addPlot(row=1, col=0)
        self.plot3 = self.plot_widget.addPlot(row=2, col=0)
        # Link x-axes so they move together
        self.plot2.setXLink(self.plot1)
        self.plot3.setXLink(self.plot1)

        # Enable grid for all plots
        self.plot1.showGrid(True, True)
        self.plot2.showGrid(True, True)
        self.plot3.showGrid(True, True)


        # Customize plot appearance
        self.plot1.getAxis('left').setPen(pg.mkPen(color='w', width=2))
        self.plot1.getAxis('bottom').setPen(pg.mkPen(color='w', width=2))
        self.plot2.getAxis('left').setPen(pg.mkPen(color='w', width=2))
        self.plot2.getAxis('bottom').setPen(pg.mkPen(color='w', width=2))
        self.plot3.getAxis('left').setPen(pg.mkPen(color='w', width=2))
        self.plot3.getAxis('bottom').setPen(pg.mkPen(color='w', width=2))

        self.curve1 = self.plot1.plot(pen=pg.mkPen(color='y', width=2), name = "Signal 1")
        self.curve4 = self.plot1.plot(pen=pg.mkPen(color='b', width=2), name = "Signal 2")
        self.curve2 = self.plot2.plot(pen=pg.mkPen(color='c', width=2))
        self.curve3 = self.plot3.plot(pen=pg.mkPen(color='m', width=2))
        ylow, yhigh = self.getylimits(self.combo_box1.currentText())
        self.plot1.setYRange(ylow, yhigh)
        ylow, yhigh = self.getylimits(self.combo_box2.currentText())
        self.plot2.setYRange(ylow, yhigh)
        ylow, yhigh = self.getylimits(self.combo_box3.currentText())
        self.plot3.setYRange(ylow, yhigh)
        layout.addLayout(self.plotbox)

        self.slidelay2 = QHBoxLayout()
        self.slidelay2.addSpacerItem(QSpacerItem(128, 10, QSizePolicy.Fixed, QSizePolicy.Expanding)) #------
        self.rangeSlider = QRangeSlider(Qt.Horizontal)
        # self.rangeSlider.valueChanged.connect(self.readRangeSlider)
        self.rangeSlider.setMinimum(0)
        self.rangeSlider.setMaximum(self.lenslider)
        # self.rangeSlider.setTracking(True)
        self.rangeSlider.setValue((0,self.lenslider))  # Default value
        self.rangeSlider.setTickPosition(QSlider.TicksBelow)
        # self.rangeSlider.setTickInterval(1)
        # self.rangeSlider.setFixedHeight(30)

        self.number_labels = {}  # Dictionary to store labels
        self.rangetotal = QVBoxLayout()
        self.rangeSliderlay = QHBoxLayout()
        self.rangeSliderlay.addSpacerItem(QSpacerItem(128, 10, QSizePolicy.Fixed, QSizePolicy.Expanding)) #------
        list1 = [i*self.slideXaxis.value()/self.lenslider for i in range(self.lenslider + 1)]
        j=1
        for i in list1:  # Adjust the range as needed
            label_name = f"number_label_{j:02d}"  # Create unique names like number_label_01, number_label_02, etc.

            number_label = QLabel(str(i))
            if j==1:
                number_label.setFixedWidth(16)
                number_label.setFixedHeight(13)
            else:
                number_label.setAlignment(Qt.AlignRight)

            self.rangeSliderlay.addWidget(number_label)
            self.number_labels[label_name] = number_label  # Store the label in the dictionary
            j = j+1
        self.slidelay2.addWidget(self.rangeSlider)
        self.slidelay2.addSpacerItem(QSpacerItem(34, 40, QSizePolicy.Fixed, QSizePolicy.Expanding))  # ------
        self.rangeSliderlay.addSpacerItem(QSpacerItem(34, 40, QSizePolicy.Fixed, QSizePolicy.Expanding))

        self.rangetotal.addLayout(self.slidelay2)
        self.rangetotal.addLayout(self.rangeSliderlay)
        layout.addLayout(self.rangetotal)
        self.rangeSliderlabel = QLabel("Time ")
        self.rangeSliderlabel.setAlignment(Qt.AlignCenter)

        # self.chooseplot.addStretch()
        # Creating input fields for each byte of the packet
        self.byte_entries = []
        control_layout = QHBoxLayout()

        for i in range(len(self.sending_vars)):
            widget = QWidget()
            widget_layout = QVBoxLayout()
            widget.setLayout(widget_layout)
            label = QLabel(self.sending_vars[i])
            label.setFont(QFont('Arial', 10, QFont.Bold))
            label.setStyleSheet("color: white;")
            entry = QLineEdit()
            entry.setText(f"{self.sending_vars_default[i]}")
            entry.setStyleSheet("background-color: #2E2E2E; color: white; border: 1px solid #5A5A5A;")
            self.byte_entries.append(entry)
            widget_layout.addWidget(label)
            widget_layout.addWidget(entry)
            control_layout.addWidget(widget)

        layout.addLayout(control_layout)

        # Button to update the packet bytes
        c1_lay = QHBoxLayout()

        # layout.addWidget(update_button)

        calc_button = QPushButton("Calculate Rise Time and Overshoot")
        calc_button.setFont(QFont('Arial', 12, QFont.Bold))
        calc_button.setStyleSheet("""  
                    QPushButton {  
                        background-color: #0000FF;  /* Green color */  
                        color: white;                /* Text color */  
                        border: 2px solid #00008B; /* Light gray */ 
                        padding: 10px;               /* Padding */  
                        border-radius: 5px;          /* Rounded corners */  
                    }  
                    QPushButton:hover {  
                background-color: #00008B;  /* Background color on hover */  
            }  
                    QPushButton:pressed {  
                        background-color: #0000FF;   /* Darker green on press */  
                    }  
                """)
        calc_button.clicked.connect(self.calculate_metrics2)
        c1_lay.addWidget(calc_button)
        update_button = QPushButton("Update Packet")
        update_button.setIcon(QIcon('update_icon.png'))  # Set your own icon here
        update_button.setFont(QFont('Arial', 12, QFont.Bold))
        update_button.setStyleSheet("""
                   QPushButton {  
            background-color: #4CAF50;  /* Original green color */  
            color: white;                /* Text color */  
            border: 2px solid #45A049;   /* Border color */  
            padding: 10px;               /* Padding */  
            border-radius: 5px;          /* Rounded corners */  
        } 
        QPushButton:hover {  
            background-color: #388E3C;   /* Darker green on hover */ 
        }    
        QPushButton:pressed {  
            background-color: #4CAF50;   /* Darker green on press */  
        }  

            """)

        update_button.clicked.connect(self.update_packet)
        c1_lay.addWidget(update_button)
        layout.addLayout(c1_lay)
        self.rt_os_lay = QHBoxLayout()
        self.overshoot_label = QLabel("Overshoot: N/A")
        self.overshoot_label.setFont(QFont('Arial', 13, QFont.Bold))
        self.overshoot_label.setStyleSheet("color: white;")
        self.rt_os_lay.addWidget(self.overshoot_label)

        self.risetime_label = QLabel("Rise Time: N/A")
        self.risetime_label.setFont(QFont('Arial', 13, QFont.Bold))
        self.risetime_label.setStyleSheet("color: white;")
        self.delay_label = QLabel("Delay: N/A")
        self.delay_label.setFont(QFont('Arial', 13, QFont.Bold))
        self.delay_label.setStyleSheet("color: white;")

        self.rt_os_lay.addWidget(self.risetime_label)
        self.rt_os_lay.addWidget(self.delay_label)

        layout.addLayout(self.rt_os_lay)
        self.rt_os_layExh = QHBoxLayout()
        self.overshoot_labelExh = QLabel("Overshoot: N/A")
        self.overshoot_labelExh.setFont(QFont('Arial', 13, QFont.Bold))
        self.overshoot_labelExh.setStyleSheet("color: white;")
        self.rt_os_lay.addWidget(self.overshoot_labelExh)

        self.risetime_labelExh = QLabel("Rise Time: N/A")
        self.risetime_labelExh.setFont(QFont('Arial', 13, QFont.Bold))
        self.risetime_labelExh.setStyleSheet("color: white;")
        self.delay_labelExh = QLabel("Delay: N/A")
        self.delay_labelExh.setFont(QFont('Arial', 13, QFont.Bold))
        self.delay_labelExh.setStyleSheet("color: white;")

        self.rt_os_lay.addWidget(self.risetime_labelExh)
        self.rt_os_lay.addWidget(self.delay_labelExh)

        layout.addLayout(self.rt_os_layExh)
        # save_fig buttom
        self.saveplotlay = QHBoxLayout()

        self.xAxisMenu = QVBoxLayout()

        label = QLabel("X-Axis")
        label.setAlignment(Qt.AlignCenter)
        self.xAxisMenu.addWidget(label)
        self.combo_box4 = QComboBox()
        self.combo_box4.setFixedSize(70, 25)
        self.combo_box4.addItems(self.listtoplot + ["Time"])
        self.combo_box4.setCurrentIndex(5)

        self.combo_box4.setStyleSheet("QComboBox { font-size: 10px; background-color: black; color: white;}")
        self.xAxisMenu.addWidget(self.combo_box4)
        self.saveplotlay.addLayout(self.xAxisMenu)

        self.yAxisMenu = QVBoxLayout()
        label = QLabel("Y-Axis")
        label.setAlignment(Qt.AlignCenter)
        self.yAxisMenu.addWidget(label)
        self.combo_box5 = QComboBox()
        self.combo_box5.setFixedSize(70, 25)
        self.combo_box5.addItems(self.listtoplot)
        self.combo_box5.setCurrentIndex(0)

        self.combo_box5.setStyleSheet("QComboBox { font-size: 10px; background-color: black; color: white;}")
        self.yAxisMenu.addWidget(self.combo_box5)

        self.saveplotlay.addLayout(self.yAxisMenu)
        self.ent1 = QLineEdit()
        self.ent1.setText(f"choosename")
        self.ent1.setStyleSheet("background-color: #2E2E2E; color: white; border: 1px solid #5A5A5A;")
        self.saveplotlay.addWidget(self.ent1)

        savefig_button = QPushButton("Save PWM-Flow Curve")
        savefig_button.setFont(QFont('Arial', 12, QFont.Bold))
        savefig_button.setStyleSheet("""  
                    QPushButton {  
                        background-color: #0000FF;  /* Green color */  
                        color: white;                /* Text color */  
                        border: 2px solid #00008B; /* Light gray */ 
                        padding: 10px;               /* Padding */  
                        border-radius: 5px;          /* Rounded corners */  
                    }  
                    QPushButton:hover {  
                background-color: #00008B;  /* Background color on hover */  
            }  
                    QPushButton:pressed {  
                        background-color: #0000FF;   /* Darker green on press */  
                    }  
                """)
        savefig_button.clicked.connect(self.savefig)
        self.saveplotlay.addWidget(savefig_button)
        layout.addLayout(self.saveplotlay)


        self.timer = QTimer()
        self.timer.timeout.connect(self.update_plot)
        self.timer.start(75)
    def mousePressEvent(self, event):
        print(event.globalPos())

    # def mouse_click_event(self, event):
        # Get mouse click position
        # pos = event[0]  # event is a list of mouse events
        # if self.plot_widget.sceneBoundingRect().contains(pos):
        #     mouse_point = self.plot_widget.plotItem.vb.mapSceneToView(pos)
        #     x = mouse_point.x()
        #     y = mouse_point.y()
        print(event.pos())
    def xdurationset(self):
        self.time_of_plot = int( self.slideXaxis.value()  / self.time_interval)
        list1 = [i*self.slideXaxis.value()/self.lenslider for i in range(self.lenslider+1)]
        j=1
        for i in list1:  # Adjust the range as needed
            self.number_labels[f"number_label_{j:02d}"].setText(str(i))
            j = j+1

    def toggle_pause(self):
        self.paused = not self.paused
        self.pause_button.setText("Resume" if self.paused else "Pause")

        if self.pause_button.text() == "Resume":

            self.pause_button.setStyleSheet("""  
                QPushButton {  
                    background-color: #4CAF50; /* Green */  
                    color: white;               /* Text color */  
                    border: none;               /* No border */  
                    padding: 10px;              /* Padding */  
                    border-radius: 5px;         /* Rounded corners */  
                }  
                QPushButton:pressed {  
                    background-color: #D32F2F;  /* Darker red on press */  
                }  
            """)
        else:
            self.pause_button.setStyleSheet("""  
                QPushButton {  
                    background-color: #F44336; /* Red */  
                    color: white;               /* Text color */  
                    border: none;               /* No border */  
                    padding: 10px;              /* Padding */  
                    border-radius: 5px;         /* Rounded corners */  
                }  
                QPushButton:pressed {  
                    background-color: #45A049;  /* Darker green on press */  
                }  
            """)
        return
    def handle_data(self, values):
        self.data_queue.append(values)

    def smooth_data(self, data):
        if len(data) < self.smoothing_window_size:
            return data
        smoothed_data = np.convolve(data, np.ones(self.smoothing_window_size) / self.smoothing_window_size, mode='valid')
        return np.concatenate((data[:self.smoothing_window_size - 1], smoothed_data))
    def data_mapping(self,entry):
        if entry == "Pressure":
            return self.turboFanPressure
        if entry == "Flow":
            return self.turboFanFlow
        if entry == "Speed":
            return self.turboFanSpeed
        if entry == "Current":
            return self.turboFanCurrent
        if entry == "Valve PWM":
            return self.turboFanValvePWM



        if entry == "Air Flow":
            return self.AirFlow
        if entry == "O2 Flow":
            return self.O2Flow
        if entry == "Proxy Flow":
            return self.ProxyFlow
        if entry == "Exh Pre":
            return self.ExhPressure
        if entry == "Inh Pre":
            return self.InhPressure
        if entry == "Exh PWM":
            return self.Valve_PWM
        if entry == "Time":
            return self.time_values
        if entry == "Inh Flag":
            return self.InhFlag
        if entry == "Flow Setpoint":
            return self.flowSetpoint
        if entry == "Flow Flag":
            return self.flowFlag
        if entry == "Air PWM":
            return self.airPWM




    def toggle_scale(self):
        # Check the current text of the button
        if self.button_auto_scale.text() == "Auto Scale On":
            self.auto_scale_on = False
            self.button_auto_scale.setText("Auto Scale Off")

            self.button_auto_scale.setStyleSheet("""  
                QPushButton {  
                    background-color: #F44336; /* Red */  
                    color: white;               /* Text color */  
                    border: none;               /* No border */  
                    padding: 10px;              /* Padding */  
                    border-radius: 5px;         /* Rounded corners */  
                }  
                QPushButton:pressed {  
                    background-color: #D32F2F;  /* Darker red on press */  
                }  
            """)
        else:
            self.button_auto_scale.setText("Auto Scale On")
            self.auto_scale_on = True
            self.reset_auto_range_state()
            self.button_auto_scale.setStyleSheet("""  
                QPushButton {  
                    background-color: #4CAF50; /* Green */  
                    color: white;               /* Text color */  
                    border: none;               /* No border */  
                    padding: 10px;              /* Padding */  
                    border-radius: 5px;         /* Rounded corners */  
                }  
                QPushButton:pressed {  
                    background-color: #45A049;  /* Darker green on press */  
                }  
            """)
    def update_plot(self):
        current_time = time.time()



        if self.data_queue:
            self.value_all.extend(self.data_queue)
            self.data_queue = []
            if len(self.value_all) > self.time_of_plot:
                self.value_all = self.value_all[-self.time_of_plot:]

        if self.value_all:
            self.values1, self.values2, self.values3, self.values4, self.values5, self.values6, self.values7, self.values8, self.values9, self.values10  = zip(*self.value_all)
            self.time_values = [i * self.time_interval for i in range(len(self.values1))]

            self.turboFanCounter = self.smooth_data(self.values1)
            self.turboFanFlow = self.smooth_data(self.values2)
            self.turboFanValvePWM = self.smooth_data(self.values3)
            self.turboFanSpeed = self.smooth_data(self.values4)
            self.turboFanPressure = self.smooth_data(self.values5)
            self.turboFanCurrent = self.smooth_data(self.values6)



            self.ExhPressure = self.smooth_data(self.values1)
            self.InhPressure = self.smooth_data(self.values2)
            self.AirFlow = self.smooth_data(self.values3)
            self.O2Flow = self.smooth_data(self.values4)
            self.Valve_PWM = self.values5
            self.ProxyFlow = self.smooth_data(self.values6)
            # self.InhFlag = self.smooth_data(self.values7)
            self.InhFlag = self.values7
            self.flowSetpoint = self.values8
            self.flowFlag = self.values9
            self.airPWM = (self.values10)
            # print(self.data_mapping(self.combo_box1.currentText()))
            plot1_data = self.data_mapping(self.combo_box1.currentText())
            plot2_data = self.data_mapping(self.combo_box2.currentText())
            plot3_data = self.data_mapping(self.combo_box3.currentText())

            if not self.paused:
                self.dataPlot1 = plot1_data
                self.curve1.setData(self.time_values, plot1_data)
                if self.combo_box1.currentText() == "Air Flow":
                    self.curve4.setData(self.time_values, self.flowSetpoint)
                else:
                    self.curve4.setData([], [])
                self.curve2.setData(self.time_values, plot2_data)
                self.curve3.setData(self.time_values, plot3_data)
                self.inhFlagRealtime = self.InhFlag

                if self.auto_scale_on:
                    self.apply_smoothed_auto_range(self.plot1, plot1_data, 'plot1')
                    self.apply_smoothed_auto_range(self.plot2, plot2_data, 'plot2')
                    self.apply_smoothed_auto_range(self.plot3, plot3_data, 'plot3')
                else:
                    self.apply_manual_y_range(self.plot1, self.combo_box1.currentText())
                    self.apply_manual_y_range(self.plot2, self.combo_box2.currentText())
                    self.apply_manual_y_range(self.plot3, self.combo_box3.currentText())

    def getylimits(self,entry):
        if entry in ["Air Flow", "O2 Flow", "Proxy Flow", "Flow"]:
            return self.Flowylim[0], self.Flowylim[1]
        if entry in ["Exh Pre", "Inh Pre", "Pressure"]:
            return self.Pressureylim[0], self.Pressureylim[1]
        if entry == "Fan Speed":
            return self.Fan_Speedylim[0], self.Fan_Speedylim[1]
        if entry == "Valve PWM":
            return self.Valve_PWMylim[0], self.Valve_PWMylim[1]
        if entry == "Valve Curr":
            return self.Valve_currylim[0], self.Valve_currylim[1]
        if entry == "Current":
            return self.Valve_currylim[0], self.Valve_currylim[1]
        if entry == "Inh Flag":
            return self.Flagylim[0], self.Flagylim[1]
        if entry == "Flow Setpoint":
            return self.Flowylim[0], self.Flowylim[1]
        if entry == "Flow Flag":
            return self.Flagylim[0], self.Flagylim[1]
        if entry == "Air PWM":
            return self.Valve_PWMylim[0], self.Valve_PWMylim[1]

    def reset_auto_range_state(self):
        self.auto_range_state = {
            'plot1': None,
            'plot2': None,
            'plot3': None
        }

    def apply_manual_y_range(self, plot_widget, combo_text):
        ylow, yhigh = self.getylimits(combo_text)
        plot_widget.enableAutoRange('y', False)
        plot_widget.setYRange(ylow, yhigh, padding=0)

    def apply_smoothed_auto_range(self, plot_widget, data, state_key):
        if data is None:
            return
        data_array = np.asarray(data)
        if data_array.size == 0:
            return

        finite_values = data_array[np.isfinite(data_array)]
        if finite_values.size == 0:
            return

        y_min = float(finite_values.min())
        y_max = float(finite_values.max())

        if y_min == y_max:
            padding = max(1.0, abs(y_min) * 0.05)
        else:
            padding = (y_max - y_min) * 0.1

        target_low = y_min - padding
        target_high = y_max + padding
        previous = self.auto_range_state.get(state_key)

        if previous is None:
            new_low, new_high = target_low, target_high
        else:
            factor = self.auto_range_smoothing
            new_low = previous[0] + factor * (target_low - previous[0])
            new_high = previous[1] + factor * (target_high - previous[1])

        self.auto_range_state[state_key] = (new_low, new_high)
        plot_widget.enableAutoRange('y', False)
        plot_widget.setYRange(new_low, new_high, padding=0)


    def savefig(self):
        # Create a plot
        plt.figure()
        xSaveData = self.data_mapping(self.combo_box4.currentText())
        ySaveData = self.data_mapping(self.combo_box5.currentText())
        plt.plot(xSaveData, ySaveData)  # Plot value4 vs. value1
        plt.title(f"{self.combo_box4.currentText()}-{self.combo_box5.currentText()} Curve")
        plt.xlabel(self.combo_box4.currentText())
        plt.ylabel(self.combo_box5.currentText())
        plt.grid(True)

        # Save the plot to a file
        location = f"D:/Turbo Fan/Valve_Design/comparison of diffrent seat distance/{self.combo_box4.currentText()}_{self.combo_box5.currentText()}_{self.byte_entries[2].text()}_{self.ent1.text()}.png"
        plt.savefig(location, dpi=300)  # You can change the filename and DPI as needed
        plt.close()  # Close the plot to free up memory
    def calculate_metrics2(self):
        endTime = (self.rangeSlider.value()[1]/self.lenslider)*self.slideXaxis.value()
        if len(self.inhFlagRealtime)<(endTime/self.time_interval):
            print("Please wait until time reach its end")
            return

        startTime = (self.rangeSlider.value()[0]/self.lenslider)*self.slideXaxis.value()
        endSample = int(endTime/self.time_interval)
        startSample = int(startTime/self.time_interval)
        inhFlagCalc = np.array(self.inhFlagRealtime)[startSample:endSample-1]
        dataPlotCalc = np.array(self.dataPlot1)[startSample:endSample-1]

        inhStartInd = []
        exhStartInd = []

        for i in range(1, len(inhFlagCalc)):
            if inhFlagCalc[i] > inhFlagCalc[i - 1]:  # Check for Inhalation start
                inhStartInd.append(i)  # Append the index of the toggle
            elif inhFlagCalc[i] < inhFlagCalc[i - 1]: # Check for Exhalation start
                exhStartInd.append(i)  # Append the index of the toggle
        inhStartTime = np.array(inhStartInd)*self.time_interval
        exhStartTime = np.array(exhStartInd) * self.time_interval

        ## metric computation for first INH phase
        if inhStartInd  and exhStartInd:
            desiredSamplesStart = inhStartInd[0]
            exhStart = exhStartInd[0]
            if inhStartInd[0]<exhStartInd[0]: #inh phase starts firsly
                if len(inhStartInd)>1:
                    exhEnd = inhStartInd[1]
                desiredSamplesEnd = exhStartInd[0]

            else:
                exhEnd = inhStartInd[0]
                if len(exhStartInd)>1:
                    desiredSamplesEnd = exhStartInd[1]
                else:
                    print(f"there is no one complete inh phase")

                    return
        else:
            print(f"there is no one complete inh phase")
            return

        # parameter calculation for inh phase
        dataPlotCalcExh = dataPlotCalc
        dataPlotCalc = dataPlotCalc[desiredSamplesStart:desiredSamplesEnd]

        rise_manner = True
        if dataPlotCalc[-1] < dataPlotCalc[0]:  # if it fall instead of rise
            rise_manner = False
            dataPlotCalc = [-1 * value for value in dataPlotCalc]  # Multiply each element by -1

        setpoint_Flow = dataPlotCalc[-1]
        max_Flow = max(dataPlotCalc)

        overshoot1 = ((max_Flow - setpoint_Flow) / (setpoint_Flow - dataPlotCalc[0] + 0.00001)) * 100

        rise_start_value1 = 0.1 * (setpoint_Flow - dataPlotCalc[0]) + dataPlotCalc[0]
        rise_end_value1 = 0.85 * (setpoint_Flow - dataPlotCalc[0]) + dataPlotCalc[0]
        delayList =[]
        riseList = []
        for i in range(len(dataPlotCalc)):
            if dataPlotCalc[i]>rise_start_value1:
                delayList.append(i)
            if dataPlotCalc[i]>rise_end_value1:
                riseList.append(i)

        rise_start_time1 = riseList[0]-delayList[0]


        if rise_start_time1 is not None:
            if rise_manner:
                # print(f"Rise Starts at: {rise_start_time1:.2f} seconds")
                # print(f"Rise Ends at: {rise_end_time1:.2f} seconds")
                print(f"Rise Time duration is: {(rise_start_time1*self.time_interval*1000):.2f} miliseconds")
            else:
                # print(f"Fall Starts at: {rise_start_time1:.2f} seconds")
                # print(f"Fall Ends at: {rise_end_time1:.2f} seconds")
                print(f"Fall Time duration is: {(rise_start_time1*self.time_interval*1000):.2f} miliseconds")
        else:
            print("Rise or Fall Time : Could not be determined within the selected interval.")

        print(f"Overshoot of Flow is: {overshoot1:.2f}%")

        if overshoot1 is not None:
            self.overshoot_label.setText(f"Overshoot: {overshoot1:.2f}%")
        if rise_start_time1 is not None:
            self.risetime_label.setText(f"Rise Time: {rise_start_time1*self.time_interval*1000:.2f}ms")
        if delayList[0] is not None:
            self.delay_label.setText(f"Delay: {delayList[0]*self.time_interval*1000:.2f}ms")




        print(self.rangeSlider.value())

        print(len(self.dataPlot1))
        dataPlotCalc = dataPlotCalcExh[exhStart:exhEnd]

        rise_manner = True
        if dataPlotCalc[-1] < dataPlotCalc[0]:  # if it fall instead of rise
            rise_manner = False
            dataPlotCalc = [-1 * value for value in dataPlotCalc]  # Multiply each element by -1

        setpoint_Flow = dataPlotCalc[-1]
        max_Flow = max(dataPlotCalc)

        overshoot1 = ((max_Flow - setpoint_Flow) / (setpoint_Flow - dataPlotCalc[0] + 0.00001)) * 100

        rise_start_value1 = 0.1 * (setpoint_Flow - dataPlotCalc[0]) + dataPlotCalc[0]
        rise_end_value1 = 0.85 * (setpoint_Flow - dataPlotCalc[0]) + dataPlotCalc[0]
        delayList =[]
        riseList = []
        for i in range(len(dataPlotCalc)):
            if dataPlotCalc[i]>rise_start_value1:
                delayList.append(i)
            if dataPlotCalc[i]>rise_end_value1:
                riseList.append(i)

        rise_start_time1 = riseList[0]-delayList[0]


        if rise_start_time1 is not None:
            if rise_manner:
                # print(f"Rise Starts at: {rise_start_time1:.2f} seconds")
                # print(f"Rise Ends at: {rise_end_time1:.2f} seconds")
                print(f"Rise Time duration is: {(rise_start_time1*self.time_interval*1000):.2f} miliseconds")
            else:
                # print(f"Fall Starts at: {rise_start_time1:.2f} seconds")
                # print(f"Fall Ends at: {rise_end_time1:.2f} seconds")
                print(f"Fall Time duration is: {(rise_start_time1*self.time_interval*1000):.2f} miliseconds")
        else:
            print("Rise or Fall Time : Could not be determined within the selected interval.")

        print(f"Overshoot of Flow is: {overshoot1:.2f}%")

        if overshoot1 is not None:
            self.overshoot_labelExh.setText(f"Overshoot: {overshoot1:.2f}%")
        if rise_start_time1 is not None:
            self.risetime_labelExh.setText(f"Rise Time: {rise_start_time1*self.time_interval*1000:.2f}ms")
        if delayList[0] is not None:
            self.delay_labelExh.setText(f"Delay: {delayList[0]*self.time_interval*1000:.2f}ms")
    def calculate_metrics(self):
        # self.dataPlot1
        if len(self.values1)<self.time_of_plot-1:
            return
        rise_manner = True
        # start_index = int(start_time / self.time_interval)
        # end_index = int(end_time / self.time_interval)

        start_index = 0
        end_index = len(self.values1)-1

        interval_values = self.values1[start_index:end_index + 1]
        interval_time = [i * self.time_interval for i in range(start_index, end_index + 1)]
        Flow= self.values1
        Flow = list(Flow)
        if not Flow:
            print("No values in the selected interval.")
            return
        if Flow[-1] < Flow[0]:  # if it fall instead of rise
            rise_manner = False
            Flow = [-1 * value for value in Flow]  # Multiply each element by -1

        setpoint_Flow = Flow[-1]
        max_Flow = max(Flow)

        overshoot1 = ((max_Flow - setpoint_Flow) / (setpoint_Flow - Flow[0] + 0.00001)) * 100

        rise_start_value1 = 0.1 * (setpoint_Flow - Flow[0]) + Flow[0]
        rise_end_value1 = 0.85 * (setpoint_Flow - Flow[0]) + Flow[0]
        try:
            rise_start_time1 = next(
                interval_time[i] for i, value in enumerate(Flow) if value >= rise_start_value1)
            rise_end_time1 = next(interval_time[i] for i, value in enumerate(Flow) if
                                  value >= rise_end_value1 and interval_time[i] >= rise_start_time1 + 0.04)
            rise_time1 = rise_end_time1 - rise_start_time1
        except StopIteration:
            rise_time1 = None

        if rise_time1 is not None:
            if rise_manner:
                print(f"Rise Starts at: {rise_start_time1:.2f} seconds")
                print(f"Rise Ends at: {rise_end_time1:.2f} seconds")
                print(f"Rise Time duration is: {(rise_time1 * 1000):.2f} miliseconds")
            else:
                print(f"Fall Starts at: {rise_start_time1:.2f} seconds")
                print(f"Fall Ends at: {rise_end_time1:.2f} seconds")
                print(f"Fall Time duration is: {(rise_time1 * 1000):.2f} miliseconds")
        else:
            print("Rise or Fall Time : Could not be determined within the selected interval.")

        print(f"Overshoot of Flow is: {overshoot1:.2f}%")

        if overshoot1 is not None:
            self.overshoot_label.setText(f"Overshoot: {overshoot1:.2f}%")
        if rise_time1 is not None:
            self.risetime_label.setText(f"Rise Time: {rise_time1:.2f}s")

    def update_packet(self):
        try:
            for entry in self.byte_entries:
                value = entry.text()
                print(value)
            j = 3

            for i, entry in enumerate(self.byte_entries):

                byte_value = int(entry.text())
                if i == 0:  # Kp_Speed
                    if 0 <= byte_value <= 65535:
                        self.packet[j + 1], self.packet[j] = divmod(byte_value, 256)
                        j = j + 2
                    else:
                        raise ValueError(f"KP_Speed out of range (0-65535). {byte_value} {i},")
                if i == 1:  # KI_Speed
                    if 0 <= byte_value <= 65535:
                        self.packet[j + 1], self.packet[j] = divmod(byte_value, 256)
                        j = j + 2
                    else:
                        raise ValueError(f"KI_Speed out of range (0-65535). {byte_value} {i},")
                if i == 2:  # Set_Speed
                    if 0 <= byte_value <= 65535:
                        self.packet[j + 1], self.packet[j] = divmod(byte_value, 256)
                        j = j + 2
                    else:
                        raise ValueError(f"Set_Speed out of range (0-65535). {byte_value} {i},")
                if i == 3:  # KP_Flow
                    if 0 <= byte_value <= 65535:
                        self.packet[j + 1], self.packet[j] = divmod(byte_value, 256)
                        j = j + 2
                    else:
                        raise ValueError(f"KP_Flow out of range (0-65535). {byte_value} {i},")
                if i == 4:  # KI_Flow
                    if 0 <= byte_value <= 65535:
                        self.packet[j + 1], self.packet[j] = divmod(byte_value, 256)
                        j = j + 2
                    else:
                        raise ValueError(f"KI_Flow out of range (0-65535). {byte_value} {i},")
                if i == 5:  # SetPoint_Flow
                    if 0 <= byte_value <= 65535:
                        self.packet[j + 1], self.packet[j] = divmod(byte_value, 256)
                        j = j + 2
                    else:
                        raise ValueError(f"SetPoint_Flow out of range (0-65535). {byte_value} {i},")
                if i == 6:  # Cntrl_mode
                    if 0 <= byte_value <= 4:
                        self.packet[j] = byte_value
                    else:
                        raise ValueError(f"Cntrl_mode out of range (0-4). {byte_value} {i},")
            print("Packet updated:", self.packet)
        except ValueError as e:
            print("Invalid input:", e)

    # def send_packet(self):
        # while True:
            # //self.serial_thread.ser.write(self.packet)
            # time.sleep(2)  # Send the packet every 2 seconds

if __name__ == '__main__':
    app = QApplication(sys.argv)

    # Set a modern style for the application
    app.setStyle(QStyleFactory.create('Fusion'))

    # Set a dark palette
    palette = app.palette()
    palette.setColor(palette.Window, QColor(53, 53, 53))
    palette.setColor(palette.WindowText, Qt.white)
    palette.setColor(palette.Base, QColor(25, 25, 25))
    palette.setColor(palette.AlternateBase, QColor(53, 53, 53))
    palette.setColor(palette.ToolTipBase, Qt.white)
    palette.setColor(palette.ToolTipText, Qt.white)
    palette.setColor(palette.Text, Qt.white)
    palette.setColor(palette.Button, QColor(53, 53, 53))
    palette.setColor(palette.ButtonText, Qt.white)
    palette.setColor(palette.BrightText, Qt.red)
    palette.setColor(palette.Link, QColor(42, 130, 218))
    palette.setColor(palette.Highlight, QColor(42, 130, 218))
    palette.setColor(palette.HighlightedText, Qt.black)
    app.setPalette(palette)

    port = 'COM9'
    baud_rate = 230400
    start_sequence = bytearray([0xAA, 0xFF, 0xDC])
    packet_length = 41
    time_interval = 0.0025

    plotter = SerialPlotter(port, baud_rate, start_sequence, packet_length, time_interval)
    plotter.show()

    sys.exit(app.exec_())
