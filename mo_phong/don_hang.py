"""Thông tin và các mốc xử lý của một đơn giao hàng."""

from math import isfinite


class DonHang:
    def __init__(self, ma_don, ma_diem_lay, ma_tram_giao, luc_tao_giay=0.0):
        if not isfinite(luc_tao_giay) or luc_tao_giay < 0:
            raise ValueError("Thời điểm tạo đơn phải là số giây hữu hạn, không âm.")

        self.ma_don = ma_don
        self.ma_diem_lay = ma_diem_lay
        self.ma_tram_giao = ma_tram_giao
        self.luc_tao_giay = luc_tao_giay

        self.ma_xe = None
        self.trang_thai = "cho_phan_nhiem"
        self.luc_bat_dau_giay = None
        self.luc_lay_xong_giay = None
        self.luc_giao_xong_giay = None

    def co_the_phan_lai(self):
        return self.luc_bat_dau_giay is None

    def phan_cong(self, ma_xe):
        """Đổi xe dự kiến trước khi đơn bắt đầu, hoặc đưa đơn về hàng chờ."""
        if not self.co_the_phan_lai():
            return False
        if ma_xe is not None and (not isinstance(ma_xe, str) or not ma_xe.strip()):
            return False

        self.ma_xe = ma_xe
        if ma_xe is None:
            self.trang_thai = "cho_phan_nhiem"
        else:
            self.trang_thai = "da_phan_cong"
        return True

    def bat_dau(self, ma_xe, luc_giay):
        if self.trang_thai != "da_phan_cong" or ma_xe != self.ma_xe:
            return False
        if not isfinite(luc_giay) or luc_giay < self.luc_tao_giay:
            return False

        self.luc_bat_dau_giay = luc_giay
        self.trang_thai = "di_lay_hang"
        return True

    def xac_nhan_lay_hang(self, luc_giay):
        if self.trang_thai != "di_lay_hang":
            return False
        if not isfinite(luc_giay) or luc_giay < self.luc_bat_dau_giay:
            return False

        self.luc_lay_xong_giay = luc_giay
        self.trang_thai = "di_giao_hang"
        return True

    def xac_nhan_giao_hang(self, luc_giay):
        if self.trang_thai != "di_giao_hang":
            return False
        if not isfinite(luc_giay) or luc_giay < self.luc_lay_xong_giay:
            return False

        self.luc_giao_xong_giay = luc_giay
        self.trang_thai = "da_giao"
        return True
