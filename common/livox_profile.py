class Profile:
    def __init__(self, output_comm = print):
        self.combo_mode_scan = 'однолучевой'
        self.combo_coord_system = 'декартова'
        self.NumFrames = 2500
        self.TimeRun = 10
        self.output_comm = output_comm
        self.data_type = 2
        self.IMU_data = 'off'
    
    def DataType_changer(self):
        if self.combo_mode_scan + self.combo_coord_system == "однолучевойдекартова":
            self.data_type = 2
        if self.combo_mode_scan + self.combo_coord_system == "двухлучевойдекартова":
            self.data_type = 4
        if self.combo_mode_scan + self.combo_coord_system == "трёхлучевойдекартова":
            self.data_type = 7
        if self.combo_mode_scan + self.combo_coord_system == "однолучевойсферическая":
            self.data_type = 3
        if self.combo_mode_scan + self.combo_coord_system == "двухлучевойсферическая":
            self.data_type = 5
        if self.combo_mode_scan + self.combo_coord_system == "трёхлучевойсферическая":
            self.data_type = 8
    
    def combo_mode_scan_change(self, param):
        if param.lower() in ['однолучевой','двухлучевой','трёхлучевой']:
            self.combo_mode_scan = param.lower()
            self.DataType_changer()
            return 0
        else:
            self.output_comm('параметр находится вне допустимых значений')
            self.output_comm('допустимые значения: "Однолучевой","Двухлучевой","Трёхлучевой"')
            return -1

    def combo_coord_system_change(self, param):
        if param.lower() in ['декартова','сферическая']:
            self.combo_coord_system = param.lower()
            self.DataType_changer()
            return 0
        else:
            self.output_comm('параметр находится вне допустимых значений')
            self.output_comm('допустимые значения: "Декартова","Сферическая"')
            return -1

    def NumFrames_change(self, param):
        if (param > 0) and (param <= 25000):
            self.NumFrames = param
            return 0
        else:
            self.output_comm('параметр находится вне допустимых значений')
            self.output_comm('допустимые значения: от 1 до 25000')
            return -1

    def TimeRun_change(self, param):
        if (param > 0) and (param <= 25000):
            self.TimeRun = param
            return 0
        else:
            self.output_comm('параметр находится вне допустимых значений')
            self.output_comm('допустимые значения: от 1 до 25000')
            return -1

    def IMU_data_change(self, param):
        if param.lower() in ['off','on']:
            self.IMU_data = param.lower()
            return 0
        else:
            self.output_comm('параметр находится вне допустимых значений')
            self.output_comm('допустимые значения: "off", "on"')
            return -1

    
    
