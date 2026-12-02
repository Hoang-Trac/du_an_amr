"""Kênh truyền tin theo điểm lấy; chỉ chuyển tin, không phân xử quyền đi."""

from dataclasses import dataclass


@dataclass(frozen=True)
class BanTinDiemLay:
    ma_xe: str
    diem_lay: str
    phien: str
    trang_thai: str
    vi_tri: tuple
    o_cho: tuple | None
    san_sang: bool
    dong_y: tuple | None
    luc_gui: float


class KenhLienLac:
    def __init__(self):
        self._dang_ky = {}
        self._cho_gui = []
        self._hop_thu = {}
        self.so_tin_da_gui = 0

    def dang_ky(self, ma_xe, diem_lay):
        self._dang_ky[ma_xe] = diem_lay
        self._hop_thu.setdefault(ma_xe, [])

    def gui(self, tin):
        self._cho_gui.append(tin)

    def chuyen_tin(self):
        # Chuyển cả lượt rồi mới đọc: kết quả không phụ thuộc thứ tự cập nhật xe.
        for tin in self._cho_gui:
            self.so_tin_da_gui += 1
            for ma, diem in self._dang_ky.items():
                if ma != tin.ma_xe and diem == tin.diem_lay:
                    self._hop_thu[ma].append(tin)
        self._cho_gui.clear()

    def nhan(self, ma_xe):
        tin = self._hop_thu.get(ma_xe, [])
        self._hop_thu[ma_xe] = []
        return tin
