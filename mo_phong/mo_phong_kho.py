"""Vòng mô phỏng kho và phối hợp các bộ điều khiển AMR."""

from itertools import combinations, product
from math import cos, dist, floor, sin
from pathlib import Path
from random import Random

from .ban_do import BanDoKho
from .don_hang import DonHang
from .lidar import LidarMoPhong
from .robot import Robot
from thuat_toan.q_learning import ChonXeTheoQ
from thuat_toan.quan_ly_doi_xe import QuanLyDoiXe, _chieu_len_doan, _khoang_cach_binh_phuong


class XeDay:
    """Vật cản vuông chuyển động qua lại theo một tuyến liên tục."""

    def __init__(self, ma, cac_diem, van_toc, canh):
        self.ma = ma
        self.cac_diem = cac_diem
        self.van_toc_m_s = van_toc
        self.canh_met = canh
        self.quang_duong_met = 0.0
        self.chieu_di = 1
        self.so_nhip_bi_chan = 0
        self._do_dai_doan = [dist(a, b) for a, b in zip(cac_diem, cac_diem[1:])]
        self._do_dai_tuyen = sum(self._do_dai_doan)

    def hop(self, sau_giay=0.0):
        s = (self.quang_duong_met + self.chieu_di * self.van_toc_m_s * sau_giay) % (2 * self._do_dai_tuyen)
        s = min(s, 2 * self._do_dai_tuyen - s)
        for i, do_dai in enumerate(self._do_dai_doan):
            if s <= do_dai or i == len(self._do_dai_doan) - 1:
                s = min(s, do_dai)
                dau, cuoi = self.cac_diem[i:i + 2]
                x, y = (a + (b - a) * s / do_dai for a, b in zip(dau, cuoi))
                nua = self.canh_met / 2
                return x - nua, y - nua, x + nua, y + nua
            s -= do_dai


class MoPhongKho:
    BUOC_GIAY = 0.10
    CHO_TRUOC_KHI_TIM_LAI_GIAY = 3.0
    KHOANG_TIEN_TOI_THIEU_MET = 0.10

    def __init__(self, ban_do, bo_chon_q, so_xe_day=None, hat_giong=7, so_xe=4, *, hat_giong_don=None):
        self.ban_do = ban_do
        self._ngau_nhien_don = Random(hat_giong_don)
        self.cac_xe = {}
        self.cac_tia_theo_xe = {}
        self._so_nhip = 0
        self.luc_giay = 0.0
        self.cac_hop_them_met = []
        self._rong_met = ban_do.so_cot * ban_do.canh_o_met
        self._cao_met = ban_do.so_hang * ban_do.canh_o_met
        cac_cho_do = ban_do.bai_do["cac_cho_do"]
        if type(so_xe) is not int or not 1 <= so_xe <= len(cac_cho_do):
            raise ValueError("Số robot phải nằm trong giới hạn của bãi đỗ.")
        for cho in cac_cho_do[:so_xe]:
            ma = cho["ma_xe"]
            o = tuple(cho["o_xuat_phat"])
            self.cac_xe[ma] = Robot(ma, ban_do.tam_o_sang_met(o), huong_rad=QuanLyDoiXe.HUONG_DO_RAD,
                                    lidar=LidarMoPhong(ban_do))
            self.cac_xe[ma].khoi_tao_lien_lac(hat_giong)
        self.quan_ly_doi_xe = QuanLyDoiXe(self, bo_chon_q, cac_cho_do[:so_xe], hat_giong)
        self.cac_xe_day = self._tao_xe_day(so_xe_day, Random(hat_giong))

    @classmethod
    def doc_du_lieu(cls, thu_muc=None, so_xe_day=None, hat_giong=7, so_xe=4, *, hat_giong_don=None):
        thu_muc = Path(thu_muc) if thu_muc is not None else Path(__file__).resolve().parents[1] / "du_lieu"
        ban_do = BanDoKho.doc_tu_json(thu_muc / "ban_do.json", hat_giong)
        bo_chon_q = ChonXeTheoQ.doc(thu_muc / "bang_q.json", hat_giong, hoc=True)
        return cls(ban_do, bo_chon_q, so_xe_day, hat_giong, so_xe, hat_giong_don=hat_giong_don)

    @property
    def cac_don(self):
        return self.quan_ly_doi_xe.cac_don

    @property
    def so_don_da_giao(self):
        return self.quan_ly_doi_xe.so_don_da_giao

    @property
    def da_xong(self):
        return self.quan_ly_doi_xe.da_xong

    @property
    def cac_luot_cap_quyen(self):
        return self.quan_ly_doi_xe.cac_luot_cap_quyen

    def them_don(self, don):
        self.quan_ly_doi_xe.them_don(don)

    def them_cac_don_ngau_nhien(self, so_don=1, *, luc_tao_giay=None):
        """Tạo đơn từ bản đồ, ưu tiên các cặp lấy–giao chưa có trong lượt."""
        cac_cap = list(product(
            (diem["ma"] for diem in self.ban_do.khu_lay_hang["cac_diem"]),
            (tram["ma"] for tram in self.ban_do.khu_giao_hang["cac_tram"]),
        ))
        cac_cap_da_co = {(don.ma_diem_lay, don.ma_tram_giao) for don in self.cac_don.values()}
        cac_cap_moi = [cap for cap in cac_cap if cap not in cac_cap_da_co]
        so_cap_moi = min(so_don, len(cac_cap_moi))
        cac_cap_chon = self._ngau_nhien_don.sample(cac_cap_moi, so_cap_moi)
        if so_cap_moi < so_don:
            cac_cap_chon.extend(self._ngau_nhien_don.choices(cac_cap, k=so_don - so_cap_moi))

        luc_tao = self.luc_giay if luc_tao_giay is None else luc_tao_giay
        cac_don_moi = []
        chi_so = len(self.cac_don) + 1
        for diem, tram in cac_cap_chon:
            while f"DH{chi_so}" in self.cac_don:
                chi_so += 1
            don = DonHang(f"DH{chi_so}", diem, tram, luc_tao)
            self.them_don(don)
            cac_don_moi.append(don)
            chi_so += 1
        return cac_don_moi

    def xe_giu_tram(self, ma_tram):
        return self.quan_ly_doi_xe.xe_giu_tram(ma_tram)

    def doi_vat_can_tinh(self, o):
        """Đặt hoặc bỏ vật cản mà LiDAR phát hiện khi xe đang chạy."""
        x, y = o
        canh = self.ban_do.canh_o_met
        hop = (x * canh, y * canh, (x + 1) * canh, (y + 1) * canh)
        if hop in self.cac_hop_them_met:
            self.cac_hop_them_met.remove(hop)
            return False
        if not self.ban_do.o_duoc_dat_vat_can(o):
            raise ValueError("Chọn ô trống ngoài điểm phục vụ, bãi đỗ và cửa nút giao.")
        for xe in self.cac_xe.values():
            ho = xe.ban_kinh_met + xe.khoang_ho_an_toan_met
            if _khoang_cach_binh_phuong(xe.vi_tri_met, hop) < ho ** 2:
                raise ValueError("Ô này đang quá gần robot.")
        if any(self._hai_hop_cham(hop, xd.hop()) for xd in self.cac_xe_day):
            raise ValueError("Ô này đang có xe đẩy.")
        self.cac_hop_them_met.append(hop)
        return True

    def cap_nhat(self):
        cac_diem_bam = self.quan_ly_doi_xe.bat_dau_nhip(self.BUOC_GIAY)
        self._di_chuyen(cac_diem_bam)
        self.quan_ly_doi_xe.ket_thuc_nhip()
        self._so_nhip += 1
        self.luc_giay = round(self._so_nhip * self.BUOC_GIAY, 8)

    @staticmethod
    def _diem_phia_trong_vat_can(vi_tri_xe, diem_cham):
        # Đi thêm một phần rất nhỏ theo chiều tia để xác định phía bị chiếm của mép ô.
        x, y = diem_cham
        return x + (x - vi_tri_xe[0]) * 1e-7, y + (y - vi_tri_xe[1]) * 1e-7

    def _tim_lai_tuyen(self, xe, td, diem_can, duoc_phep):
        canh = self.ban_do.canh_o_met
        o_xe = tuple(floor(v / canh) for v in xe.vi_tri_met)
        r = xe.ban_kinh_met + xe.khoang_ho_an_toan_met
        o_can = set()
        diem_quy_o = [self._diem_phia_trong_vat_can(xe.vi_tri_met, diem) for diem in diem_can]
        for x, y in (*diem_quy_o, *td.diem_chan):
            cot, hang = floor(x / canh), floor(y / canh)
            o_can.add((cot, hang))
            for i in range(cot - 1, cot + 2):
                for j in range(hang - 1, hang + 2):
                    o = i, j
                    if dist((x, y), self.ban_do.tam_o_sang_met(o)) < r:
                        o_can.add(o)
        o_can.discard(o_xe)
        cot_xe, hang_xe = o_xe
        cac_o_ke = [(cot_xe + dc, hang_xe + dh) for dc, dh in ((1, 0), (-1, 0), (0, 1), (0, -1))]
        ban_do = self.ban_do
        cac_o_ke.sort(key=lambda o: dist(xe.vi_tri_met, ban_do.tam_o_sang_met(o)))
        for dau in (o_xe, *cac_o_ke):
            if dau in o_can or not ban_do.o_di_duoc(dau):
                continue
            tam = ban_do.tam_o_sang_met(dau)
            if not xe.dieu_khien._doan_duong_trong(xe.vi_tri_met, tam, diem_can, r, duoc_phep):
                continue
            if dau != o_xe:
                # Chỉ nối sang ô kế bên nếu bước đó hợp luật làn và cửa trạm.
                noi = self.quan_ly_doi_xe.lap_tuyen.tim_duong(o_xe, dau, o_cam_them=o_can)
                if noi is None or noi["cac_o"] != [o_xe, dau]:
                    continue
            da_doi_tuyen = self.quan_ly_doi_xe.tim_lai_tuyen(xe, dau, o_can)
            if dau == o_xe or da_doi_tuyen:
                return da_doi_tuyen
        return False

    def _diem_chan_tuyen(self, xe, diem_can, *, xet_phia_truoc=False):
        """L?y c?c ?i?m LiDAR n?m trong h?nh lang 1,8 m d?c tuy?n s?p ?i."""
        dau = xe.vi_tri_met
        tam_xet = 1.8
        ban_kinh = xe.ban_kinh_met + xe.khoang_ho_an_toan_met
        diem_chan = set()
        canh = self.ban_do.canh_o_met
        o_xe = tuple(floor(v / canh) for v in dau)
        cac_diem_va_o = []
        for diem in diem_can:
            diem_trong_o = self._diem_phia_trong_vat_can(xe.vi_tri_met, diem)
            o = tuple(floor(v / canh) for v in diem_trong_o)
            cac_diem_va_o.append((diem, o))

        i = xe.chi_so_diem_bam
        if xet_phia_truoc and i + 1 < len(xe.tuyen_duong_met):
            moc, tiep = xe.tuyen_duong_met[i:i + 2]
            dai = dist(moc, tiep)
            if dai > 0:
                doc, ngang = _chieu_len_doan(dau, moc, tiep[0]-moc[0], tiep[1]-moc[1], dai)
                if 0 < doc <= dai and ngang < ban_kinh:
                    i += 1
        for cuoi in xe.tuyen_duong_met[i:]:
            dai = dist(dau, cuoi)
            if dai < 1e-8:
                continue
            dx, dy = cuoi[0] - dau[0], cuoi[1] - dau[1]
            o_cuoi = tuple(floor(v / canh) for v in cuoi)
            for diem, o in cac_diem_va_o:
                doc, ngang = _chieu_len_doan(diem, dau, dx, dy, dai)
                trong_hanh_lang = 0 <= doc <= min(dai, tam_xet) and ngang < ban_kinh
                # Tia chạm mép vẫn cho biết ô A* sắp đi vào đang bị chiếm.
                chan_o_sap_den = dai <= tam_xet and o == o_cuoi and o != o_xe
                if trong_hanh_lang or chan_o_sap_den:
                    diem_chan.add(diem)
            tam_xet -= dai
            if tam_xet <= 0:
                break
            dau = cuoi
        return tuple(sorted(diem_chan))

    def _thu_doi_tuyen_bi_chan(self, xe, td, cac_tia, duoc_phep):
        diem_can, _, _ = xe.dieu_khien._du_lieu_lidar(xe, cac_tia)
        diem_chan = self._diem_chan_tuyen(xe, diem_can, xet_phia_truoc=True)
        canh = self.ban_do.canh_o_met
        cac_o = {tuple(floor(v / canh) for v in self._diem_phia_trong_vat_can(xe.vi_tri_met, p))
                 for p in diem_chan
                 if not any(_khoang_cach_binh_phuong(p, hop) < 1e-10
                            for hop in self.ban_do.cac_hop_vat_can_met)}
        cu = td.theo_doi_chan_tuyen
        td.theo_doi_chan_tuyen = {o: cu.get(o, self.luc_giay) for o in cac_o}
        if not cac_o or self.luc_giay < td.luc_thu_lai:
            return False
        if self.luc_giay - min(td.theo_doi_chan_tuyen.values()) < self.CHO_TRUOC_KHI_TIM_LAI_GIAY:
            return False
        diem_moi = [p for p in diem_can if not any(
            _khoang_cach_binh_phuong(p, hop) < 1e-10 for hop in self.ban_do.cac_hop_vat_can_met)]
        td.luc_thu_lai = self.luc_giay + 2.5
        return self._tim_lai_tuyen(xe, td, diem_moi, duoc_phep)

    def _thoat_ket(self, xe, cac_tia, duoc_phep, lenh_dwa):
        ma = xe.ma_xe
        td = self.quan_ly_doi_xe._tien_do[ma]
        if (td.o_dich is None or self.quan_ly_doi_xe.quan_ly_nut.diem_cho(ma) is not None
                or any(self.quan_ly_doi_xe.quan_ly_nut.co_quyen(ma, luot.ma_nut) for luot in td.cac_luot_qua)):
            td.luc_bi_chan = None
            td.diem_bat_dau_lui = None
            td.theo_doi_chan_tuyen.clear()
            return None
        if (td.diem_bat_dau_lui is not None and xe.van_toc_tien_m_s >= 0.0
                and lenh_dwa["co_quy_dao"] and lenh_dwa["van_toc_tien_m_s"] > 0.0):
            # Nếu xe bị giữ khi lùi và đã tìm được cung tiến, thử đi tới ở nhịp này.
            td.diem_bat_dau_lui = None
            td.luc_bi_chan = None
            td.diem_chan = ()
            return None
        if (td.luc_bi_chan is None or td.vi_tri_bat_dau_cho is None
                or (td.diem_bat_dau_lui is None
                    and dist(xe.vi_tri_met, td.vi_tri_bat_dau_cho) >= self.KHOANG_TIEN_TOI_THIEU_MET)):
            td.luc_bi_chan = self.luc_giay
            td.vi_tri_bat_dau_cho = xe.vi_tri_met
        can_cho = (self.luc_giay - td.luc_bi_chan < self.CHO_TRUOC_KHI_TIM_LAI_GIAY
                   or self.luc_giay < td.luc_thu_lai)
        if td.diem_bat_dau_lui is None and can_cho and not td.cho_loi_thong:
            if td.giai_doan in ("vao_tram", "den_lay", "ve_bai", "roi_tram") and self._thu_doi_tuyen_bi_chan(xe, td, cac_tia, duoc_phep):
                xe.diem_nham_met = None
                return 0.0, 0.0
            return None
        diem_can, _, _ = xe.dieu_khien._du_lieu_lidar(xe, cac_tia)
        diem_can_dong = [diem for diem in diem_can
                         if not any(_khoang_cach_binh_phuong(diem, hop) < 1e-10
                                    for hop in self.ban_do.cac_hop_vat_can_met)]
        if td.diem_bat_dau_lui is None:
            if not can_cho:
                td.luc_thu_lai = self.luc_giay + 2.5
                if self._tim_lai_tuyen(xe, td, diem_can_dong, duoc_phep):
                    xe.diem_nham_met = None
                    return 0.0, 0.0
                sau = self._buoc_lui_roi_o_can(xe, diem_can)
                if sau is not None:
                    # Xét lại tuyến từ vị trí thực sau mỗi bước lùi ngắn.
                    td.luc_thu_lai = self.luc_giay
                    xe.diem_nham_met = sau
                    return -0.20, 0.0
            diem_chan = self._diem_chan_tuyen(xe, diem_can_dong)
            # Sau khi l?i, ki?m tra l?i ch? ch?n c? d? n? ?? n?m ngo?i ?i?m nh?n tr??c.
            diem_chan_cu = tuple(diem for diem in diem_can_dong
                                 if any(dist(cu, diem) < 0.22 for cu in td.diem_chan))
            con_chan = diem_chan + diem_chan_cu
            if (td.cho_loi_thong and lenh_dwa["co_quy_dao"]
                    and lenh_dwa["van_toc_tien_m_s"] > 0.0):
                td.cho_loi_thong = False
                td.diem_chan = ()
                td.luc_bi_chan = None
                return None
            if not con_chan:
                td.diem_chan = ()
                td.cho_loi_thong = False
                return None
            if can_cho:
                xe.diem_nham_met = xe.vi_tri_met
                return 0.0, 0.0
            if td.cho_loi_thong:
                xe.diem_nham_met = xe.vi_tri_met
                return 0.0, 0.0
            td.diem_chan = tuple(self._diem_phia_trong_vat_can(xe.vi_tri_met, diem) for diem in diem_chan)
            td.diem_bat_dau_lui = xe.vi_tri_met
        r = xe.ban_kinh_met + xe.khoang_ho_an_toan_met
        vi_tri = xe.vi_tri_met
        con_lai = 0.45 - dist(vi_tri, td.diem_bat_dau_lui)
        toc_lui = min(0.20, max(0.0, con_lai) / self.BUOC_GIAY)
        sau = xe.du_doan_chuyen_dong(-toc_lui, 0.0, self.BUOC_GIAY)[0]
        if toc_lui > 1e-8 and xe.dieu_khien._doan_duong_trong(vi_tri, sau, diem_can, r, duoc_phep):
            xe.diem_nham_met = sau
            return -toc_lui, 0.0
        td.diem_bat_dau_lui = None
        td.luc_bi_chan = self.luc_giay
        td.vi_tri_bat_dau_cho = xe.vi_tri_met
        td.cho_loi_thong = not self._tim_lai_tuyen(xe, td, diem_can_dong, duoc_phep)
        xe.diem_nham_met = xe.vi_tri_met if td.cho_loi_thong else None
        return 0.0, 0.0

    def _trao_doi_cuc_bo(self, cac_xe, lenh):
        # Chuyển cung và bộ đếm của từng cặp; mỗi xe tự xét vai trò.
        cung = {xe.ma_xe: xe.de_xuat(lenh[xe.ma_xe]) for xe in cac_xe}
        vai_tro = {xe.ma_xe: [] for xe in cac_xe}
        cung_can_tranh = {xe.ma_xe: [] for xe in cac_xe}
        cap_dang_thuong_luong = []
        for a, b in combinations(cac_xe, 2):
            i, j = a.ma_xe, b.ma_xe
            phien_a = a.nhan_de_xuat(b, cung[i], cung[j], self._so_nhip)
            phien_b = b.nhan_de_xuat(a, cung[j], cung[i], self._so_nhip)
            if phien_a is not None and phien_b is not None:
                cap_dang_thuong_luong.append((a, b))
            for xe, ban, phien_ban in ((a, b, phien_b), (b, a, phien_a)):
                vai = xe.xet_luot(ban.ma_xe, phien_ban, self._so_nhip)
                vai_tro[xe.ma_xe].append(vai)
                if vai == "nhuong":
                    cung_can_tranh[xe.ma_xe].append((ban.ma_xe, cung[ban.ma_xe]))

        for xe in cac_xe:
            ma = xe.ma_xe
            lenh[ma] = xe.chot_lenh_thuong_luong(
                lenh[ma], cung[ma], vai_tro[ma], cung_can_tranh[ma],
            )

        # Hai xe cùng nhận cung trả lời trước khi chốt chuyển động của cặp.
        for a, b in cap_dang_thuong_luong:
            i, j = a.ma_xe, b.ma_xe
            cung_a, cung_b = a.de_xuat(lenh[i]), b.de_xuat(lenh[j])
            lenh[i] = a.kiem_tra_lenh_thuong_luong(lenh[i], j, cung_b)
            lenh[j] = b.kiem_tra_lenh_thuong_luong(lenh[j], i, cung_a)

    def _di_chuyen(self, cac_diem_bam):
        cac_xe = tuple(self.cac_xe.values())
        hop_xe_day = [xe_day.hop() for xe_day in self.cac_xe_day]
        lenh = {}
        for xe in cac_xe:
            ma = xe.ma_xe
            td = self.quan_ly_doi_xe._tien_do[ma]
            xe.cung_an_toan = []
            duoc_phep = self._tao_gioi_han(xe)
            diem, tuyen_tham_chieu, goc_sap_toi = self.quan_ly_doi_xe._diem_dieu_khien(xe, cac_diem_bam[ma])
            if diem is None:
                xe.diem_nham_met = None
                self.cac_tia_theo_xe.pop(ma, None)
                toc_quay = 0.0
                if td.giai_doan == "canh_huong_do":
                    goc = self.quan_ly_doi_xe._goc_con_lai_khi_do(xe)
                    toc_quay = max(-1.0, min(1.0, goc / self.BUOC_GIAY))
                lenh[ma] = (0.0, toc_quay)
                continue
            cac_tia = xe.quet_lidar(cac_xe, self.cac_hop_them_met + hop_xe_day)
            self.cac_tia_theo_xe[ma] = cac_tia
            # Giới hạn trên bản đồ giữ đúng 10 cm, kể cả sát vách bãi đỗ.
            ket_qua = xe.tinh_lenh_di_chuyen(
                diem, cac_tia, self.BUOC_GIAY, duoc_phep=duoc_phep,
                tuyen_tham_chieu=tuyen_tham_chieu, goc_sap_toi=goc_sap_toi,
                vao_bai=(td.giai_doan == "ve_bai"
                         and diem == xe.tuyen_duong_met[-1]),
            )
            xe.diem_nham_met = ket_qua["diem_nham_met"]
            dang_nhuong = any(
                abs(self.cac_xe[ma_ban].van_toc_tien_m_s) > 0.025
                for ma_ban in xe.huong_giu_cho
            )
            lenh_thoat = None
            if not dang_nhuong:
                lenh_thoat = self._thoat_ket(xe, cac_tia, duoc_phep, ket_qua)
            else:
                td.theo_doi_chan_tuyen.clear()
                td.luc_bi_chan = None
            if lenh_thoat is not None:
                xe.cung_an_toan = []
            lenh[ma] = lenh_thoat or (ket_qua["van_toc_tien_m_s"], ket_qua["van_toc_quay_rad_s"])

        self._trao_doi_cuc_bo(cac_xe, lenh)

        # Kiem tra than xe day o vi tri hien tai truoc khi thuc thi lenh.
        for xe in cac_xe:
            ma = xe.ma_xe
            v, w = lenh[ma]
            nguong = (xe.ban_kinh_met + xe.khoang_ho_an_toan_met) ** 2
            if v and any(_khoang_cach_binh_phuong(xe.du_doan_chuyen_dong(v, w, luc)[0], hop) < nguong - 1e-9
                         for luc in (self.BUOC_GIAY / 2, self.BUOC_GIAY)
                         for hop in hop_xe_day):
                lenh[ma] = (0.0, w)

        self.quan_ly_doi_xe.dieu_phoi_lenh_vao_diem_phuc_vu(lenh, self.BUOC_GIAY)

        # Chặn cả hai cung nếu chúng đụng nhau trong cùng nhịp.
        for _ in range(len(cac_xe)):
            can_dung = set()
            for a, b in combinations(cac_xe, 2):
                if any(dist(a.du_doan_chuyen_dong(*lenh[a.ma_xe], luc)[0],
                            b.du_doan_chuyen_dong(*lenh[b.ma_xe], luc)[0]) < 0.60 - 1e-9
                       for luc in (self.BUOC_GIAY / 2, self.BUOC_GIAY)):
                    can_dung.update((a.ma_xe, b.ma_xe))
            if not any(lenh[ma][0] != 0 for ma in can_dung):
                break
            for ma in can_dung:
                lenh[ma] = 0.0, lenh[ma][1]

        for xe in cac_xe:
            ma = xe.ma_xe
            xe.cap_nhat_chuyen_dong(*lenh[ma], self.BUOC_GIAY)
            self.quan_ly_doi_xe.nhan_vi_tri(xe)

        for xe_day in self.cac_xe_day:
            hop_cu = xe_day.hop()
            hop_moi = xe_day.hop(self.BUOC_GIAY)
            co_cho = (all(_khoang_cach_binh_phuong(xe.vi_tri_met, hop_moi)
                          >= max(0.35 ** 2, min(0.40 ** 2, _khoang_cach_binh_phuong(xe.vi_tri_met, hop_cu))) - 1e-9
                          for xe in cac_xe)
                      and all(khac is xe_day or not self._hai_hop_cham(hop_moi, khac.hop())
                              for khac in self.cac_xe_day)
                      and all(not self._hai_hop_cham(hop_moi, hop) for hop in self.cac_hop_them_met))
            if co_cho:
                xe_day.quang_duong_met += xe_day.chieu_di * xe_day.van_toc_m_s * self.BUOC_GIAY
                xe_day.so_nhip_bi_chan = 0
            else:
                xe_day.so_nhip_bi_chan += 1
                if xe_day.so_nhip_bi_chan >= 8:
                    xe_day.chieu_di *= -1
                    xe_day.so_nhip_bi_chan = 0

    def _buoc_lui_roi_o_can(self, xe, diem_can):
        dau = xe.vi_tri_met
        sau = xe.du_doan_chuyen_dong(-0.20, 0.0, self.BUOC_GIAY)[0]
        dx, dy = sau[0] - dau[0], sau[1] - dau[1]
        r = xe.ban_kinh_met + xe.khoang_ho_an_toan_met
        cac_hop_sat = []
        for hop in self.cac_hop_them_met:
            d2 = _khoang_cach_binh_phuong(dau, hop)
            if d2 >= r ** 2:
                continue
            if d2 < xe.ban_kinh_met ** 2 or not any(
                    _khoang_cach_binh_phuong(p, hop) < 1e-10 for p in diem_can):
                return None
            # Pháp tuyến từ điểm gần nhất trên hộp tới tâm xe.
            nx = dau[0] - min(max(dau[0], hop[0]), hop[2])
            ny = dau[1] - min(max(dau[1], hop[1]), hop[3])
            if nx * dx + ny * dy <= 0:
                return None
            cac_hop_sat.append(hop)
        if not cac_hop_sat:
            return None
        kiem_tra = self._tao_gioi_han(xe, cac_hop_sat)
        for p in diem_can:
            if any(_khoang_cach_binh_phuong(p, hop) < 1e-10 for hop in cac_hop_sat):
                continue
            # Khoảng cách nhỏ nhất tới cả đoạn lùi, kể cả vật ở sau đuôi.
            t = min(1.0, max(0.0, ((p[0]-dau[0])*dx + (p[1]-dau[1])*dy) / (dx*dx + dy*dy)))
            if dist(p, (dau[0]+t*dx, dau[1]+t*dy)) < r:
                return None
        if kiem_tra(sau, self.BUOC_GIAY):
            return sau
        return None

    def _tao_gioi_han(self, xe, cac_hop_bo_qua=()):
        khoang_an_toan = xe.ban_kinh_met + xe.khoang_ho_an_toan_met
        nguong = khoang_an_toan ** 2
        x0, y0 = xe.vi_tri_met
        tam_xet = 2.2
        hop_gan = [hop for hop in self.ban_do.cac_hop_vat_can_met + self.cac_hop_them_met
                   if hop not in cac_hop_bo_qua and hop[0] <= x0 + tam_xet and hop[2] >= x0 - tam_xet
                   and hop[1] <= y0 + tam_xet and hop[3] >= y0 - tam_xet]
        nut_cam = [hop for ma, hop in self.quan_ly_doi_xe._hop_nut.items()
                   if not self.quan_ly_doi_xe.quan_ly_nut.co_quyen(xe.ma_xe, ma)
                   and _khoang_cach_binh_phuong((x0, y0), hop) <= tam_xet ** 2]

        cho_ngoai_khu_ke = self.quan_ly_doi_xe.dang_cho_lay_ngoai_khu_ke(xe)

        def duoc_phep(diem, luc):
            x, y = diem
            return ((not cho_ngoai_khu_ke or not self.quan_ly_doi_xe._trong_khu_ke(diem))
                    and khoang_an_toan <= x <= self._rong_met - khoang_an_toan
                    and khoang_an_toan <= y <= self._cao_met - khoang_an_toan
                    and all(_khoang_cach_binh_phuong(diem, hop) >= nguong for hop in hop_gan)
                    and all(_khoang_cach_binh_phuong(diem, hop) > xe.ban_kinh_met ** 2 for hop in nut_cam))
        return duoc_phep

    @staticmethod
    def _hai_hop_cham(a, b):
        return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]

    def _tao_xe_day(self, so_xe_day, ngau_nhien):
        cau_hinh = self.ban_do.xe_day
        if so_xe_day is None:
            so_xe_day = cau_hinh["so_xe_mac_dinh"]
        if type(so_xe_day) is not int or not 0 <= so_xe_day <= cau_hinh["so_xe_toi_da"]:
            raise ValueError("Số xe đẩy phải nằm trong giới hạn bản đồ.")
        cac_xe_day = []
        canh = self.ban_do.canh_o_met
        # Xe đẩy rộng một ô lưu thông ở lối thoáng quanh kệ.
        o_khu_ke = {(x, y) for x in range(self.ban_do.so_cot) for y in range(self.ban_do.so_hang)
                    if self.ban_do.quy_tac_tai_o((x, y)) == "bam_phai"}
        cac_o = [(x, y) for x in range(1, self.ban_do.so_cot - 1)
                 for y in range(1, self.ban_do.so_hang - 1)
                 if self.ban_do.o_di_duoc((x, y)) and (x, y) not in o_khu_ke]
        for i in range(so_xe_day):
            for _ in range(100):
                dau, dich = ngau_nhien.sample(cac_o, 2)
                o_cam = o_khu_ke | {(23, y) for y in range(6, 17)} if i == 0 else o_khu_ke
                tuyen = self.quan_ly_doi_xe.lap_tuyen.tim_duong(dau, dich, o_cam_them=o_cam)
                if tuyen is None or tuyen["quang_duong_met"] < 4 * canh:
                    continue
                xe_day = XeDay(f"XD{i + 1}", tuyen["cac_diem_met"], cau_hinh["van_toc_met_giay"],
                               cau_hinh["canh_o"] * canh)
                hop = xe_day.hop()
                if any(_khoang_cach_binh_phuong(xe.vi_tri_met, hop) < 0.35 ** 2 for xe in self.cac_xe.values()):
                    continue
                if not any(self._hai_hop_cham(hop, xe_khac.hop()) for xe_khac in cac_xe_day):
                    cac_xe_day.append(xe_day)
                    break
            else:
                raise RuntimeError("Không tìm được tuyến cho xe đẩy.")
        return cac_xe_day
