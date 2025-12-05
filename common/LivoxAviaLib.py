from tables import table
from bitstring import BitArray, Bits, BitStream
import socket
import struct
import os
import numpy as np

table = table()
table_16 = table.table16.get_table()
table_32 = table.table32.get_table()

def CheckSum16(data, table):
    crc = BitArray('0x4c49') #Ключ контрольной суммы
    ff = BitArray(uint = 255, length = 16)
    data = BitArray(data)
    length = len(data)//8
    for i in range(length):
        byte = BitArray(uint = 0, length = 8)+data[i*8:i*8+8]
        crc = (crc >> 8) ^ BitArray(table[int.from_bytes(((crc & ff) ^ byte).tobytes())])
    crc = crc.tobytes()
    return crc

def CheckSum32(data, table):
    crc = BitArray('0x564f580a')^BitArray('0xffffffff') #Ключ контрольной суммы
    ff = BitArray(uint = 255, length = 32)
    data = BitArray(data)
    length = len(data)//8
    for i in range(length):
        byte = BitArray(uint = 0, length = 24)+data[i*8:i*8+8]
        crc = (crc >> 8) ^ BitArray(table[int.from_bytes(((crc & ff) ^ byte).tobytes())])
    crc = crc ^ BitArray('0xffffffff')
    crc = crc.tobytes()
    return crc

class LivoxAviaLib:
    def __init__(self,
                 udp = None,
                 CheckSum16 = CheckSum16,
                 CheckSum32 = CheckSum32,
                 table_16 = table_16,
                 table_32 = table_32):
        #Класс передачи данных
        self.udp = udp
        #Функции обработки данных
        self.CheckSum16 = CheckSum16
        self.CheckSum32 = CheckSum32
        #Константы классов
        self.data_type = [None,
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
        
        self.table_16 = table_16
        self.table_32 = table_32
        self.ip_lidar = '192.168.1.131'
        self.listen_port = 55000          #Порт приёма Broadcast messedge
        socket_55000 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        socket_55000.bind(('0.0.0.0', self.listen_port))
        
        self.lidar_command_port = 65000   #Порт принимающий команды управления лидаром
        self.socket_65000 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket_65000.bind(('0.0.0.0', self.lidar_command_port))
        
        self.send_command_port = 50001    #Порт отсылающий команды управления лидаром
        self.socket_55001 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket_55001.bind(('0.0.0.0', self.send_command_port))
        
        self.send_data_port = 60001       #Порт отсылающий данные облака точек
        self.socket_60001 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket_60001.bind(('0.0.0.0', self.send_data_port))
        
        self.recv_data_port = 50002       #Порт принимающий данные облака точек и данные гироскопов и акселерометров
        self.socket_50002 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket_50002.bind(('0.0.0.0', self.recv_data_port))
        
        self.send_IMU_data_port = 60003   #Порт отправляющий данные гироскопов и акселерометров
        self.socket_60003 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket_60003.bind(('0.0.0.0', self.send_IMU_data_port))
        
        #Объявление объектов внутренних классов
        self.handshake = self.handshake_node(self.ip_lidar,  #Запрос соединения с лидаром
                                             self.listen_port,
                                             self.lidar_command_port,
                                             self.recv_data_port,
                                             self.CheckSum16,
                                             self.CheckSum32,
                                             self.table_16,
                                             self.table_32,
                                             self.socket_55001)
        
        self.IMU_data_freq = self.IMU_data_freq_node(self.ip_lidar,
                                             self.lidar_command_port,
                                             self.send_command_port,
                                             self.socket_55001,
                                             self.CheckSum16,
                                             self.CheckSum32,
                                             self.table_16,
                                             self.table_32)
        
        self.disconnect = self.disconnect_node(self.ip_lidar,  #Разрыв соединения с лидаром
                                               self.lidar_command_port,
                                               self.send_command_port,
                                               self.socket_55001)

        self.queryDeviceInformation = self.queryDeviceInformation_node(self.ip_lidar,  #Запрос информации от лидара
                                                                       self.lidar_command_port,
                                                                       self.socket_55001)

        self.heartbeat = self.heartbeat_node(self.ip_lidar,
                                             self.lidar_command_port,
                                             self.send_command_port,
                                             self.socket_55001)
        
        self.sampling = self.sampling_node(self.ip_lidar,
                                           self.lidar_command_port,
                                           self.send_command_port,
                                           self.socket_55001)

        self.data = self.data_node(self.socket_50002,
                                   self.data_type)

        self.data_mode = self.data_mode_node(self.ip_lidar,
                                             self.lidar_command_port,
                                             self.send_command_port,
                                             self.socket_55001,
                                             self.CheckSum16,
                                             self.CheckSum32,
                                             self.table_16,
                                             self.table_32)

        self.change_coord_system = self.change_coord_system_node(self.ip_lidar,
                                             self.lidar_command_port,
                                             self.send_command_port,
                                             self.socket_55001,
                                             self.CheckSum16,
                                             self.CheckSum32,
                                             self.table_16,
                                             self.table_32)
        
        print('Библиотека инициализирована')
        

    class handshake_node:
        def __init__(self,
                     ip_lidar,
                     listen_port,
                     lidar_command_port,
                     recv_data_port,
                     CheckSum16,
                     CheckSum32,
                     table_16,
                     table_32,
                     udp):

            self.ip_lidar = ip_lidar
            self.udp = udp
            self.listen_port = listen_port
            self.lidar_command_port = lidar_command_port
            self.recv_data_port = recv_data_port
            self.CheckSum16 = CheckSum16
            self.CheckSum32 = CheckSum32
            self.table_16 = table_16
            self.table_32 = table_32

            self.handler = b'\xaa\x01\x19\x00\x00\x00\x00'
            self.data = b'\x00\x01\xc0\xa8\x01\x02\x52\xc3\x51\xc3\x52\xc3'
            
        def set(self):
            HandlerCheckSum = self.CheckSum16(self.handler, self.table_16)
            data = self.handler + HandlerCheckSum[::-1] + self.data
            FrameCheckSum = self.CheckSum32(data, self.table_32)
            frame = data + FrameCheckSum[::-1]
            self.udp.sendto(frame, (self.ip_lidar, self.lidar_command_port))
        
        def get(self):
            data, addr = self.udp.recvfrom(16)
            return data


    class disconnect_node:
        def __init__(self,
                     ip_lidar,
                     lidar_command_port,
                     send_command_port,
                     udp):
            
            self.ip_lidar = ip_lidar
            self.udp = udp
            self.lidar_command_port = lidar_command_port
            self.send_command_port = send_command_port
            
        def set(self):
            frame = b'\xaa\x01\x10\x00\x01\x0b\x00\xcc\xb7\x00\x06\x00\xf4\xf4\x30\x7d'
            self.udp.sendto(frame, (self.ip_lidar, self.lidar_command_port))

        def get(self):
            data, addr = self.udp.recvfrom(16)
            return data

    class queryDeviceInformation_node:
        def __init__(self,
                     ip_lidar,
                     lidar_command_port,
                     udp):
            
            self.ip_lidar = ip_lidar
            self.udp = udp
            self.lidar_command_port = lidar_command_port
            
        def set(self):
            frame = b'\xaa\x01\x10\x00\x01\x0b\x00\xcc\xb7\x00\x06\x00\xf4\xf4\x30\x7d'
            self.udp.sendto(frame, (self.ip_lidar, self.lidar_command_port))

        def get(self):
            data, addr = self.udp.recvfrom(16)

    class  heartbeat_node:
        def __init__(self,
                     ip_lidar,
                     lidar_command_port,
                     send_command_port,
                     udp):
            self.ip_lidar = ip_lidar
            self.lidar_command_port = lidar_command_port
            self.send_command_port = send_command_port
            self.udp = udp
            
        def set(self):
            frame = b'\xaa\x01\x0f\x00\x00\x00\x00\x04\xd7\x00\x03\x38\xba\x8d\x0c'
            self.udp.sendto(frame, (self.ip_lidar, self.lidar_command_port))

        def get(self):
            data, addr = self.udp.recvfrom(22)

    class sampling_node:
        def __init__(self,
                     ip_lidar,
                     lidar_command_port,
                     send_command_port,
                     udp):

            self.ip_lidar = ip_lidar
            self.lidar_command_port = lidar_command_port
            self.send_command_port = send_command_port
            self.udp = udp

        def set(self, state):
            frame_start = b'\xaa\x01\x10\x00\x00\x09\x00\xa0\xde\x00\x04\x01\x92\x95\xd8\x79'
            frame_stop = b'\xaa\x01\x10\x00\x00\x0a\x00\xc8\xf4\x00\x04\x00\x4f\xcc\xfa\x59'
            if state:
                self.udp.sendto(frame_start, (self.ip_lidar, self.lidar_command_port))
            if state == False:
                self.udp.sendto(frame_stop, (self.ip_lidar, self.lidar_command_port))

    class change_coord_system_node:
        def __init__(self,
                     ip_lidar,
                     lidar_command_port,
                     send_command_port,
                     udp,
                     CheckSum16,
                     CheckSum32,
                     table16,
                     table32):

            self.ip_lidar = ip_lidar
            self.lidar_command_port = lidar_command_port
            self.send_command_port = send_command_port
            self.udp = udp
            self.CheckSum16 = CheckSum16
            self.CheckSum32 = CheckSum32
            self.table16 = table16
            self.table32 = table32

        def set(self, coord_system):
            frame_head = b'\xaa\x01\x10\x00\x00\x09\x00'
            frame_head = frame_head + self.CheckSum16(frame_head, self.table16)[::-1]
            
            if (coord_system.lower() == 'cartesian') or coord_system.lower() == 'декартова':
                frame = frame_head + b'\x00\x05\x00' + self.CheckSum32(frame_head + b'\x00\x05\x00', self.table32)[::-1]
            if coord_system.lower() == 'spherical':
                frame = frame_head + b'\x00\x05\x01' + self.CheckSum32(frame_head + b'\x00\x05\x01', self.table32)[::-1]

            self.udp.sendto(frame, (self.ip_lidar, self.lidar_command_port))
            

    class data_mode_node:
        def __init__(self,
                     ip_lidar,
                     lidar_command_port,
                     send_command_port,
                     udp,
                     CheckSum16,
                     CheckSum32,
                     table16,
                     table32):

            self.ip_lidar = ip_lidar
            self.lidar_command_port = lidar_command_port
            self.send_command_port = send_command_port
            self.udp = udp
            self.CheckSum16 = CheckSum16
            self.CheckSum32 = CheckSum32
            self.table16 = table16
            self.table32 = table32

        def set(self, mode):
            frame_head = b'\xaa\x01\x10\x00\x00\x09\x00'
            frame_head = frame_head + self.CheckSum16(frame_head, self.table16)[::-1]
            
            if (mode.lower() == 'single') or (mode.lower() == 'однолучевой'):
                frame = frame_head + b'\x01\x06\x00' + self.CheckSum32(frame_head + b'\x01\x06\x00', self.table32)[::-1]
            if mode.lower() == 'single_strongest':
                frame = frame_head + b'\x01\x06\x01' + self.CheckSum32(frame_head + b'\x01\x06\x01', self.table32)[::-1]
            if (mode.lower() == 'dual') or (mode.lower() == 'двухлучевой'):
                frame = frame_head + b'\x01\x06\x02' + self.CheckSum32(frame_head + b'\x01\x06\x02', self.table32)[::-1]
            if (mode.lower() == 'triple') or (mode.lower() == 'трёхлучевой'):
                frame = frame_head + b'\x01\x06\x03' + self.CheckSum32(frame_head + b'\x01\x06\x03', self.table32)[::-1]

            self.udp.sendto(frame, (self.ip_lidar, self.lidar_command_port))
            
    class IMU_data_freq_node:
        def __init__(self,
                     ip_lidar,
                     lidar_command_port,
                     send_command_port,
                     udp,
                     CheckSum16,
                     CheckSum32,
                     table16,
                     table32):

            self.ip_lidar = ip_lidar
            self.lidar_command_port = lidar_command_port
            self.send_command_port = send_command_port
            self.udp = udp
            self.CheckSum16 = CheckSum16
            self.CheckSum32 = CheckSum32
            self.table16 = table16
            self.table32 = table32

        def set(self, mode):
            frame_head = b'\xaa\x01\x0d\x00\x00\x09\x00'
            frame_head = frame_head + self.CheckSum16(frame_head, self.table16)[::-1]
            if mode == 'on':
                frame = frame_head + b'\x01\x08\x01' + self.CheckSum32(frame_head + b'\x01\x08\x01', self.table32)[::-1]
            if mode == 'off':
                frame = frame_head + b'\x01\x08\x00' + self.CheckSum32(frame_head + b'\x01\x08\x00', self.table32)[::-1]
            self.udp.sendto(frame, (self.ip_lidar, self.lidar_command_port))

        def get(self):
            frame_head = b'\xaa\x01\x0c\x00\x00\x09\x00'
            frame_head = frame_head + self.CheckSum16(frame_head, self.table16)[::-1]
            frame = frame_head + b'\x01\x08' + self.CheckSum32(frame_head + b'\x01\x08', self.table32)[::-1]


    class data_node:
        def __init__(self,
                     socket_50002,
                     data_type):
            
            self.socket_50002 = socket_50002
            self.data_type = data_type
            self.socket_50002.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1362*10)
            self.socket_50002.setblocking(True)

        def get(self, num_type_data):
            try:
                if num_type_data == 2:
                    data, addr = self.socket_50002.recvfrom(1362)
                if num_type_data == 3:
                    data, addr = self.socket_50002.recvfrom(978)
##                data = np.frombuffer(data[18:], dtype = self.data_type[num_type_data])
    ##                print(len(data))
                return data
            except:
                return -1

print('Успешный импорт LivoxAviaLib')





        
