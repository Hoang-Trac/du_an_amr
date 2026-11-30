"""Trạng thái và chuyển động của từng robot trong kho."""

from math import atan2, cos, dist, isfinite, sin


class Robot:
    def __init__(self, ma_xe, vi_tri_met, huong_rad=0.0,
                 duong_kinh_met=0.50, khoang_ho_an_toan_met=0.10):
        self.ma_xe = ma_xe
        self.vi_tri_met = tuple(vi_tri_met)
        self.vi_tri_truoc_met = self.vi_tri_met
        self.diem_nham_met = None
        self.huong_rad = huong_rad
        self.ban_kinh_met = duong_kinh_met / 2
        self.khoang_ho_an_toan_met = khoang_ho_an_toan_met

        self.van_toc_tien_m_s = 0.0
        self.van_toc_quay_rad_s = 0.0
        self.tuyen_duong_met = []
        self.chi_so_diem_bam = 0

        self.don_hang_hien_tai = None
        self.dang_mang_hang = False
        self.trang_thai = "cho_don"

    def dat_tuyen_duong(self, cac_diem_met):
        self.tuyen_duong_met = [tuple(diem) for diem in cac_diem_met]
        self.chi_so_diem_bam = 0

    def diem_bam_tiep_theo(self, nguong_met=0.10):
        """Bỏ qua các điểm đã tới và trả về điểm tiếp theo trên tuyến."""
        while self.chi_so_diem_bam < len(self.tuyen_duong_met):
            diem = self.tuyen_duong_met[self.chi_so_diem_bam]
            if dist(self.vi_tri_met, diem) > nguong_met:
                return diem
            self.chi_so_diem_bam += 1
        return None

    def du_doan_chuyen_dong(self, van_toc_tien_m_s, van_toc_quay_rad_s, buoc_giay):
        """Tính vị trí và hướng sau một bước từ lệnh vận tốc."""
        if buoc_giay < 0 or not all(isfinite(v) for v in (
                van_toc_tien_m_s, van_toc_quay_rad_s, buoc_giay)):
            raise ValueError("Vận tốc phải hữu hạn và bước thời gian phải hữu hạn, không âm.")

        x, y = self.vi_tri_met
        huong_cu = self.huong_rad
        huong_moi = huong_cu + van_toc_quay_rad_s * buoc_giay

        if abs(van_toc_quay_rad_s) < 1e-9:
            quang_duong = van_toc_tien_m_s * buoc_giay
            x_moi = x + quang_duong * cos(huong_cu)
            y_moi = y + quang_duong * sin(huong_cu)
        else:
            ban_kinh_re = van_toc_tien_m_s / van_toc_quay_rad_s
            x_moi = x + ban_kinh_re * (sin(huong_moi) - sin(huong_cu))
            y_moi = y + ban_kinh_re * (cos(huong_cu) - cos(huong_moi))

        huong_moi = atan2(sin(huong_moi), cos(huong_moi))
        return (x_moi, y_moi), huong_moi

    def cap_nhat_chuyen_dong(self, van_toc_tien_m_s, van_toc_quay_rad_s, buoc_giay):
        vi_tri_moi, huong_moi = self.du_doan_chuyen_dong(
            van_toc_tien_m_s, van_toc_quay_rad_s, buoc_giay
        )
        self.vi_tri_truoc_met = self.vi_tri_met
        self.vi_tri_met = vi_tri_moi
        self.huong_rad = huong_moi
        self.van_toc_tien_m_s = van_toc_tien_m_s
        self.van_toc_quay_rad_s = van_toc_quay_rad_s

    def nhan_don(self, don_hang):
        if don_hang is None or self.don_hang_hien_tai is not None:
            return False
        self.don_hang_hien_tai = don_hang
        self.trang_thai = "di_lay_hang"
        self.dat_tuyen_duong(())
        return True

    def xac_nhan_lay_hang(self):
        if self.trang_thai != "di_lay_hang":
            return False
        self.dang_mang_hang = True
        self.trang_thai = "di_giao_hang"
        self.dat_tuyen_duong(())
        return True

    def xac_nhan_giao_hang(self):
        if self.trang_thai != "di_giao_hang":
            return False
        self.dang_mang_hang = False
        self.trang_thai = "roi_tram"
        self.dat_tuyen_duong(())
        return True

    def roi_tram_xong(self):
        """Trả lại đơn vừa giao và cho phép xe nhận đơn tiếp theo."""
        if self.trang_thai != "roi_tram":
            return None
        don_hang = self.don_hang_hien_tai
        self.don_hang_hien_tai = None
        self.trang_thai = "cho_don"
        self.dat_tuyen_duong(())
        return don_hang
