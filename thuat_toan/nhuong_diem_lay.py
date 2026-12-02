"""Mỗi xe thương lượng quyền vào lấy bằng tin nhận được từ các xe gần điểm lấy."""

from math import dist

from mo_phong.kenh_lien_lac import BanTinDiemLay


class NhuongDiemLay:
    CHU_KY_GUI = 0.20
    HAN_TIN = 0.65
    GIAY_XAC_NHAN = 0.60
    TAM_LIEN_LAC = 8.0
    CAC_TRANG_THAI_GIU = ("VAO", "LAY", "RA")
    CAC_TRANG_THAI_CHO = ("DEN_CHO", "XIN_VAO")

    def __init__(self, ma_xe):
        self.ma_xe = ma_xe
        self.diem_lay = None
        self.phien = None
        self.trang_thai = "RANH"
        self.o_cho = None
        self.vi_tri = (0.0, 0.0)
        self.san_sang = False
        self.dong_y = None
        self._tin_theo_xe = {}
        self._luc_gui = -float("inf")
        self._luc_xin = None
        self._luc_doi = 0.0

    def bat_dau(self, diem_lay, phien, o_cho):
        # Giữ các tin đã nghe trong cùng nhóm; lượt lấy mới có mã phiên mới.
        if diem_lay != self.diem_lay or phien != self.phien:
            self._tin_theo_xe.clear()
        self.diem_lay, self.phien, self.o_cho = diem_lay, phien, tuple(o_cho)
        self.trang_thai = "DEN_CHO"
        self.san_sang = False
        self.dong_y = None
        self._luc_xin = None
        self._luc_gui = -float("inf")

    def doi_trang_thai(self, trang_thai, bay_gio):
        if self.trang_thai != trang_thai:
            self.trang_thai = trang_thai
            self._luc_doi = bay_gio
            self._luc_gui = -float("inf")
        if trang_thai not in self.CAC_TRANG_THAI_CHO:
            self.o_cho = None
            self.san_sang = False
        if trang_thai == "XIN_VAO" and self._luc_xin is None:
            self._luc_xin = bay_gio

    def nhan(self, cac_tin):
        for tin in cac_tin:
            cu = self._tin_theo_xe.get(tin.ma_xe)
            if tin.diem_lay == self.diem_lay and (cu is None or tin.luc_gui >= cu.luc_gui):
                self._tin_theo_xe[tin.ma_xe] = tin

    def cac_ban_tin(self):
        return tuple(self._tin_theo_xe.values())

    def tao_tin(self, bay_gio):
        if self.diem_lay is None or bay_gio - self._luc_gui < self.CHU_KY_GUI - 1e-8:
            return None
        if self.trang_thai == "DA_RA" and bay_gio - self._luc_doi > 1.0:
            return None
        self._luc_gui = bay_gio
        return BanTinDiemLay(self.ma_xe, self.diem_lay, self.phien, self.trang_thai,
                             self.vi_tri, self.o_cho, self.san_sang, self.dong_y, bay_gio)

    def cap_nhat_bieu_quyet(self, bay_gio):
        # Tin giữ quyền cũ không tự hết hạn thành "điểm trống" khi mất liên lạc.
        nguoi_giu = [t for t in self._tin_theo_xe.values()
                     if t.trang_thai in self.CAC_TRANG_THAI_GIU]
        if nguoi_giu or self.trang_thai in self.CAC_TRANG_THAI_GIU:
            self.dong_y = None
            return
        ung_vien = [(self.ma_xe, self.phien)] if self.san_sang else []
        ung_vien.extend((t.ma_xe, t.phien) for t in self._tin_theo_xe.values()
                        if t.trang_thai == "XIN_VAO" and t.san_sang
                        and bay_gio - t.luc_gui <= self.HAN_TIN)
        self.dong_y = max(ung_vien, key=lambda p: int(p[0][1:])) if ung_vien else None

    def duoc_vao(self, bay_gio):
        phien = (self.ma_xe, self.phien)
        if (self.trang_thai != "XIN_VAO" or not self.san_sang
                or self._luc_xin is None or bay_gio - self._luc_xin < self.GIAY_XAC_NHAN
                or self.dong_y != phien):
            return False
        for tin in self._tin_theo_xe.values():
            if tin.trang_thai == "DA_RA":
                continue
            if tin.trang_thai == "DEN_CHO" and bay_gio - tin.luc_gui > self.HAN_TIN:
                continue
            if (bay_gio - tin.luc_gui > self.HAN_TIN
                    or tin.trang_thai in self.CAC_TRANG_THAI_GIU
                    or tin.dong_y != phien):
                return False
        return True

    def nhuong_o_cho(self, tam_cho, bay_gio):
        """Xe đã đứng gần ô chờ giữ chỗ trước; bằng nhau dùng ID lớn hơn."""
        hang_cua_minh = (dist(self.vi_tri, tam_cho), -int(self.ma_xe[1:]))
        for tin in self._tin_theo_xe.values():
            if (tin.trang_thai in self.CAC_TRANG_THAI_CHO and tin.o_cho == self.o_cho
                    and bay_gio - tin.luc_gui <= self.HAN_TIN
                    and (dist(tin.vi_tri, tam_cho), -int(tin.ma_xe[1:])) < hang_cua_minh):
                return True
        return False
