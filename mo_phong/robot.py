"""Trạng thái và chuyển động của từng robot trong kho."""

from random import Random
from math import atan2, cos, dist, isfinite, sin

from thuat_toan.fuzzy_dwa import FuzzyDWA


class Robot:
    def __init__(self, ma_xe, vi_tri_met, huong_rad=0.0,
                 duong_kinh_met=0.50, khoang_ho_an_toan_met=0.10, *, lidar=None):
        self.ma_xe = ma_xe
        self.lidar = lidar
        self.dieu_khien = FuzzyDWA()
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

    def quet_lidar(self, cac_xe=(), cac_hop_bo_sung_met=()):
        return self.lidar.quet(self, cac_xe, cac_hop_bo_sung_met)

    def tinh_lenh_di_chuyen(self, diem, cac_tia, buoc_giay, *, duoc_phep,
                           tuyen_tham_chieu, goc_sap_toi, vao_bai):
        return self.dieu_khien.dieu_khien(
            self, diem, cac_tia, buoc_giay, tam_duoc_phep=duoc_phep,
            du_phong_lidar_met=0.0, bam_tuyen=True,
            tuyen_tham_chieu=tuyen_tham_chieu, goc_sap_toi=goc_sap_toi,
            vao_bai=vao_bai,
        )

    def khoi_tao_lien_lac(self, hat_giong):
        self.bo_tham = Random(f"{hat_giong}-{self.ma_xe}")
        self.phien_gap = {}
        self.huong_giu_cho = {}
        self.cung_an_toan = []

    def de_xuat(self, lenh):
        # Các vị trí cách nhau 0,1 giây, cùng mốc thời gian cho cả hai xe.
        return tuple(self.du_doan_chuyen_dong(*lenh, i / 10)[0] for i in range(1, 21))

    def nhan_de_xuat(self, ban, cung, cung_ban, nhip):
        ma = ban.ma_xe
        if dist(self.vi_tri_met, ban.vi_tri_met) > 2.5:
            self.phien_gap.pop(ma, None)
            self.huong_giu_cho.pop(ma, None)
            return
        if ma not in self.phien_gap and self.cung_xung_dot(cung, cung_ban):
            self.phien_gap[ma] = (nhip + self.bo_tham.randint(1, 4), 0)
        return self.phien_gap.get(ma)

    @staticmethod
    def cung_xung_dot(cung, cung_ban):
        return any(dist(a, b) < 0.60 for a, b in zip(cung, cung_ban))

    def xet_luot(self, ma_ban, phien_ban, nhip):
        """Tự xác định vai trò từ bộ đếm riêng và bộ đếm xe kia gửi."""
        phien = self.phien_gap.get(ma_ban)
        if phien is None or phien_ban is None:
            return None
        han, lan = phien
        han_ban, _ = phien_ban
        if nhip < min(han, han_ban):
            return "cho"
        if han == han_ban and lan == 0:
            self.phien_gap[ma_ban] = (han + self.bo_tham.randint(1, 4), 1)
            return "cho"
        if (han, self.ma_xe) > (han_ban, ma_ban):
            return "nhuong"
        return "giu"

    def nen_giu_cho(self, ma_ban, cung, cung_ban):
        # Trục nối hai xe lúc bắt đầu nhường dùng để nhận ra khi xe bạn đã qua.
        x, y = self.vi_tri_met
        bx, by = cung_ban[0]
        dx, dy = bx - x, by - y
        vx, vy = cung_ban[-1][0] - bx, cung_ban[-1][1] - by
        if any(dist(self.vi_tri_met, p) < 0.60 for p in cung_ban):
            return False
        if dist(cung_ban[0], cung_ban[-1]) <= self.khoang_ho_an_toan_met / 2:
            return False
        if ma_ban in self.huong_giu_cho:
            hx, hy = self.huong_giu_cho[ma_ban]
            return dx * hx + dy * hy > 0

        if dx * vx + dy * vy >= 0 or dx * cos(self.huong_rad) + dy * sin(self.huong_rad) <= 0:
            return False
        ax, ay = cung[-1][0] - x, cung[-1][1] - y
        # Tích có hướng cho độ lệch ngang nhân với độ dài trục nối hai xe.
        lech_xe = dx * ay - dy * ax
        lech_ban = dx * vy - dy * vx
        nguong = self.khoang_ho_an_toan_met * dist(self.vi_tri_met, cung_ban[0])
        if lech_xe * lech_ban <= 0 or abs(lech_xe) <= nguong or abs(lech_ban) <= abs(lech_xe) + nguong:
            return False
        self.huong_giu_cho[ma_ban] = (dx, dy)
        return True

    def chot_lenh_thuong_luong(self, lenh, cung, vai_tro, cung_can_tranh):
        if "cho" in vai_tro:
            self.huong_giu_cho.clear()
            return 0.0, lenh[1]
        if len(cung_can_tranh) == 1 and lenh[0] >= 0:
            ma_ban, cung_ban = cung_can_tranh[0]
            if self.nen_giu_cho(ma_ban, cung, cung_ban):
                return 0.0, lenh[1]
        self.huong_giu_cho.clear()
        cung_can_tranh = [ban for _, ban in cung_can_tranh]
        if any(self.cung_xung_dot(cung, ban) for ban in cung_can_tranh):
            return self.chon_cung_tra_loi(lenh, cung_can_tranh)
        return lenh

    def kiem_tra_lenh_thuong_luong(self, lenh, ma_ban, cung_ban):
        if ma_ban in self.phien_gap and self.cung_xung_dot(self.de_xuat(lenh), cung_ban):
            return 0.0, lenh[1]
        return lenh

    def chon_cung_tra_loi(self, lenh, cac_cung_ban):
        for _, v, w in sorted(self.cung_an_toan, key=lambda mau: -mau[0]):
            cung = self.de_xuat((v, w))
            if all(all(dist(a, b) >= 0.60 for a, b in zip(cung, khac)) for khac in cac_cung_ban):
                return v, w
        return 0.0, lenh[1]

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
