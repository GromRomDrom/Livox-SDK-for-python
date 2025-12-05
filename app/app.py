import sys
import numpy as np
import socket
import asyncio
import scipy.io
import numba

import open3d as o3d

#Импорт структур графического интерфейса
from PyQt5.QtWidgets import QApplication
from PyQt5.QtWidgets import QMainWindow
from PyQt5.QtWidgets import QPushButton
from PyQt5.QtWidgets import QVBoxLayout
from PyQt5.QtWidgets import QWidget
from PyQt5.QtWidgets import QTextEdit
from PyQt5.QtWidgets import QLineEdit
from PyQt5.QtWidgets import QSpinBox
from PyQt5.QtWidgets import QFileDialog
from PyQt5.QtWidgets import QComboBox

#Импорт механизмов PyQT5
from PyQt5.QtCore import QThread
from PyQt5.QtCore import pyqtSignal

#Импорт самописных библиотек
from LivoxAviaLib import LivoxAviaLib
from tables import table
from livox_profile import Profile

@numba.njit()
def struct_data(point_cloud, voxel_size):
    cadr = np.empty((400, 200, 200), dtype = np.int16)
    for i in numba.prange(len(point_cloud)):
        x = int(point_cloud[i][0]/voxel_size)
        y = int(point_cloud[i][1]/voxel_size)+100
        z = int(point_cloud[i][2]/voxel_size)+100
        if cadr[x,y,z] < 100:
            cadr[x,y,z]+=1
    return cadr

@numba.njit()
def struct_to_pcd(struct_data, voxel_size):
    out = [[0,0,0]]
    shape = struct_data.shape
    len_x = shape[0]
    len_y = shape[1]
    len_z = shape[2]
    for x in range(len_x):
        for y in range(len_y):
            for z in range(len_z):
                if struct_data[x,y,z]>40:
                    out.append([x*voxel_size,y*voxel_size,z*voxel_size])
    return np.array(out)

@numba.njit(parallel = True)
def substruct(struct_data1, struct_data2):
    shape = struct_data1.shape
    indef_array = np.empty(shape)
    len_x = shape[0]
    len_y = shape[1]
    len_z = shape[2]
    for x in numba.prange(len_x):
        for y in numba.prange(len_y):
            for z in numba.prange(len_z):
                if (struct_data2[x,y,z]==0) and (struct_data1[x,y,z]!=0):
                    indef_array[x,y,z] = struct_data1[x,y,z] - struct_data2[x,y,z]
                else:
                    indef_array[x,y,z] = 0
                    
    return indef_array

##struct_data(np.zeros((100, 3)), 1)

def calc(struct_data3, struct_data2):
    diff = substruct(struct_data3, struct_data2)
    diff_pcd = struct_to_pcd(diff, 1)
    return diff_pcd

class IOThread(QThread):
    progress = pyqtSignal(bool)
    data = pyqtSignal(dict)
    
    def __init__(self, profile, PathResult, livox):
        super().__init__()
        self.NumFrames = profile.NumFrames
        self.TimeRun = profile.TimeRun
        self.numdatatype = profile.data_type
        self.data_mode = profile.combo_mode_scan
        self.coord_syst = profile.combo_coord_system
        self.IMU_data = profile.IMU_data
        self.PathResult = PathResult
        self.livox = livox

        self.data_types = [None,
                          None,
                          np.dtype([('x', 'i'),
                                    ('y', 'i'),
                                    ('z', 'i'),
                                    ('ref', 'B'),
                                    ('tag', 'B')]),
                          np.dtype([('r', 'I'),
                                    ('theta', 'H'),
                                    ('phi', 'H'),
                                    ('ref', 'B'),
                                    ('tag', 'B')]),
                          np.dtype([('x1', 'i'),
                                    ('y1', 'i'),
                                    ('z1', 'i'),
                                    ('ref1', 'B'),
                                    ('tag1', 'B'),
                                    ('x2', 'i'),
                                    ('y2', 'i'),
                                    ('z2', 'i'),
                                    ('ref2', 'B'),
                                    ('tag2', 'B')]),
                          np.dtype([('theta', 'H'),
                                    ('phi', 'H'),
                                    ('depth1', 'I'),
                                    ('ref1', 'B'),
                                    ('tag1', 'B'),
                                    ('depth2', 'I'),
                                    ('ref2', 'B'),
                                    ('tag2', 'B'),])]

        self.data_type = self.data_types[self.numdatatype]
        print(self.data_type)
        

    def run(self, dtype = None):
        print('Запущен поток livox')
        self.livox.handshake.set()
        self.livox.heartbeat.set()
        self.livox.data_mode.set(self.data_mode)
        self.livox.IMU_data_freq.set(self.IMU_data)
        self.livox.change_coord_system.set(self.coord_syst)
            
        self.livox.sampling.set(True)
        

        if self.numdatatype == 2:
            for j in range(self.TimeRun):
                self.out_data = []
                for i in range(self.NumFrames):
                    if i%1500 == 0:
                        self.livox.heartbeat.set()
                    data = self.livox.data.get(self.numdatatype)
                    data = np.frombuffer(data[18:], dtype = self.data_type)
                    self.out_data.append(np.hstack([data['x'].reshape(96, 1),
                                                    data['y'].reshape(96, 1),
                                                    data['z'].reshape(96, 1),
                                                    data['ref'].reshape(96, 1)]))
                self.out_data = np.vstack(self.out_data)
                scipy.io.savemat(f'{self.PathResult}/cartesian_data_{j}'+'.mat', {'points' : self.out_data})
##                self.data.emit({'points' : self.out_data[:,0:3]})

        if self.numdatatype == 3:
            for j in range(self.TimeRun):
                self.out_data = []
                for i in range(self.NumFrames):
                    if i%1500 == 0:
                        self.livox.heartbeat.set()
                    data = self.livox.data.get(self.numdatatype)
                    data = np.frombuffer(data[18:], dtype = self.data_type)
                    self.out_data.append(np.hstack([data['r'].reshape(96, 1),
                                                    data['theta'].reshape(96, 1),
                                                    data['phi'].reshape(96, 1),
                                                    data['ref'].reshape(96, 1)]))
                print(1)
                self.out_data = np.vstack(self.out_data)
                scipy.io.savemat(f'{self.PathResult}/spherical_data_{j}.mat', {'points' : self.out_data})
##                self.data.emit({'points' : self.out_data[:,0:3]})
        
        print('всё кончилось')
        self.progress.emit(True)
        self.livox.sampling.set(False)
        self.livox.disconnect.set()

class PlotThread(QThread):
    
    def __init__(self):
        super().__init__()
        self.flag_data = False
        self.flag_work = True
        self.pcd = o3d.geometry.PointCloud()
        self.vis = o3d.visualization.Visualizer()
        self.vis.create_window()
        self.vis.add_geometry(self.pcd)
        print('Всё инициаизировано')

    def plot_data_signal(self, data_dict):
        try:
            print('Данные пришли1')
            self.data_dict = data_dict
            print('Данные пришли2')
            self.data = self.data_dict['points']
##            print('Данные пришли3')
##            print(type(self.data), type(self.data[0]), len(self.data), self.data.shape)
##            self.pcd.points = o3d.utility.Vector3dVector(self.data)
##            print('Данные пришли4')
##            self.vis.update_geometry(self.pcd)
##            print('Данные пришли5')
##            self.vis.poll_events()
##            print('Данные пришли6')
##            self.flag_data = True
##            print('Данные пришли7')
        except Exception as error:
            print('ОШИБКА')

    def break_thread(self):
        print('завершаю поток')
        self.flag_work = False
        self.vis.destroy_window()
        

    def run(self):
        print('Поток запущен', self.flag_work)
        while self.flag_work:
            if self.flag_data:
                self.pcd.points = o3d.utility.Vector3dVector(self.data)
                self.vis.update_geometry(self.pcd)
                self.flag_data = False
                print(1)
                #Строит данные
            else:
                print(0)
                self.vis.poll_events()
                #Ничего не делает, если нет новых данных

class MainWindow(QMainWindow):

    plot_data_signal = pyqtSignal(dict)
    
    def __init__(self, livox):
        super().__init__()
        self.livox = livox()
        self.profile = Profile()
##        self.script = script()
        self.recv_data = np.zeros((400, 200, 200)).astype(np.int16)
        print('Функции компилируются')
        struct_data(np.zeros((100, 3)).astype(np.float64), 1)
        substruct(self.recv_data, self.recv_data)
        struct_to_pcd(self.recv_data, 1)
        print('Функции скомпилированы')

        self.datatype = 3

        #Настройка главного окна при создании объекта класса
        self.setWindowTitle('Запуск сканирования')
        self.setGeometry(100, 100, 700, 400)
        CentralWidget = QWidget()
        self.setCentralWidget(CentralWidget)
        layout = QVBoxLayout(CentralWidget)

        #Создание кнопки запуска работы программы
        self.runButton = QPushButton('START')
        self.runButton.clicked.connect(self.PusnButtonRun)
        
        #Создание диалогового поля
        self.outputArea = QTextEdit()
        self.outputArea.setReadOnly(True)
        

        #Создание поля для отображения пути
        self.PathResultField = QLineEdit()
        self.PathResultField.setReadOnly(True)
        self.PathResultField.setText('ВЫБЕРИТЕ ПАПКУ ДЛЯ РЕЗУЛЬТАТОВ')

        #Создание кнопки выбора пути для сохранения результатов
        self.PathResultButt = QPushButton('Выбрать папку результатов')
        self.PathResultButt.clicked.connect(self.SetPathResultButt)
        self.PathResult = ''
        

        #Создание поля ввода количества кадров в файле
        self.NumFramesBox = QSpinBox()
        self.NumFramesBox.setRange(1, 10000)
        self.NumFramesBox.setValue(2500)
        self.NumFramesBox.valueChanged.connect(self.ChangeNumFrames)
        self.NumFrames = 2500

        #Создание поля ввода количества кадров в файле
        self.TimeRunBox = QSpinBox()
        self.TimeRunBox.setRange(1, 3600)
        self.TimeRunBox.setValue(10)
        self.TimeRunBox.valueChanged.connect(self.ChangeTimeRun)
        self.TimeRun = 10

        #Создание выпадающего списка для выбора системы координат
        self.combo_coord_system = QComboBox()
        self.combo_coord_system.addItems(['Сферическая','Декартова'])
        self.combo_coord_system.currentTextChanged.connect(self.combo_coord_system_changer)

        #Создание выпадающего списка для выбора режима сканирования
        self.combo_mode_scan = QComboBox()
        self.combo_mode_scan.addItems(['Однолучевой','Двулучевой','Трёхлучевой'])
        self.combo_mode_scan.currentTextChanged.connect(self.combo_mode_scan_changer)
        
        #Добавление всех элементов в главное окно (Порядок влияет на порядок в главном окне)
        layout.addWidget(self.runButton)
        layout.addWidget(self.PathResultButt)
        layout.addWidget(self.PathResultField)
        layout.addWidget(self.TimeRunBox)
        layout.addWidget(self.NumFramesBox)
        layout.addWidget(self.combo_coord_system)
        layout.addWidget(self.combo_mode_scan)
        layout.addWidget(self.outputArea)

        self.data_save_thread = None

    def ChangeNumFrames(self, value):
        self.profile.NumFrames_change(value)

    def ChangeTimeRun(self, value):
        self.profile.TimeRun_change(value)

    def combo_coord_system_changer(self, coord_system):
        self.profile.combo_coord_system_change(coord_system)

    def SetPathResultButt(self):
        self.PathResult = QFileDialog.getExistingDirectory(self,
                                                           'Выберите папку результатов',
                                                           '',
                                                           QFileDialog.ShowDirsOnly | QFileDialog.DontResolveSymlinks)
        self.PathResultField.setText(self.PathResult)

    def progress(self):
        self.outputArea.append('finish')
        self.runButton.setEnabled(True)

    def load_data(self, data_dict):
        self.old_recv_data = self.recv_data
        self.recv_data = struct_data(data_dict['points']/1000, 1)
        self.calc_coord()

    def calc_coord(self):
        self.diff = substruct(self.recv_data, self.old_recv_data)
        self.diff_pcd = struct_to_pcd(self.diff, 1)
        print(self.diff_pcd)

    def PusnButtonRun(self):
        self.runButton.setEnabled(False)
        if self.data_save_thread and self.data_save_thread.isRunning():
            return
        #Создание потоков считывания и обработки данных
        self.data_save_thread = IOThread(self.profile, self.PathResult, self.livox)
##        self.data_plot_thread = PlotThread()
        
        #Подключение сигналов потоков
        self.data_save_thread.progress.connect(self.progress)
##        self.data_save_thread.data.connect(self.load_data)
##        self.data_save_thread.progress.connect(self.data_plot_thread.break_thread)
        
        #Запуск потоков
##        self.data_plot_thread.start()
        self.data_save_thread.start()

        
        


if __name__ == '__main__':
    app = QApplication(sys.argv)
    window = MainWindow(LivoxAviaLib)
    window.show()
    sys.exit(app.exec_())































##class TaskManager:
##    def __init__(self, log, numPackets, timeRun, livox):
##        self.running = False
##        self.out_array = []
##        self.log = log
##        self.numPackets = numPackets
##        self.timeRun = timeRun
##
##        self.datatype = np.dtype([('x', 'i'),
##                     ('y', 'i'),
##                     ('z', 'i'),
##                     ('ref', 'B'),
##                     ('tag', 'B')])
##        print('TaskManager готов')
##        
##    async def continious_worker(self):
##        k = 0
##        while self.running:
##            self.out_data = []
##            livox.heartbeat.set()
##            for i in range(self.numPackets):
##                data = livox.data.get(2)
##                data = np.frombuffer(data[18:], dtype = self.datatype)
##                self.out_data.append(np.hstack([data['x'].reshape(96, 1),
##                                                data['y'].reshape(96, 1),
##                                                data['z'].reshape(96, 1),
##                                                data['ref'].reshape(96, 1)]))
##            self.out_data = np.vstack(self.out_data)
##            scipy.io.savemat(f'Данные с лидара/data_{k}'+'.mat', {'points' : self.out_data})
##            self.log.append('Данные записаны')
##            k+=1
##            await asyncio.sleep(0)
##            
##    async def heartbeat(self):
##        while self.running:
##            pass
##            await asyncio.sleep(100)
##
##    async def run(self):
##        self.running = True
##        livox.sampling.set(True)
##
##        cont_task = asyncio.create_task(self.continious_worker())
##        per_task = asyncio.create_task(self.heartbeat())
##
##        await asyncio.sleep(self.timeRun)
##
##        self.running = False
##        await asyncio.gather(cont_task, per_task, return_exceptions = True)
