"""Vòng mô phỏng kho và phối hợp các bộ điều khiển AMR."""

from collections import deque
from dataclasses import dataclass, field
from itertools import combinations
from math import atan2, ceil, cos, dist, floor, pi, sin
from pathlib import Path
from random import Random

from .ban_do import BanDoKho
from .don_hang import DonHang
from .lidar import LidarMoPhong
from .kenh_lien_lac import KenhLienLac
from .robot import Robot
from thuat_toan.fuzzy_dwa import FuzzyDWA
from thuat_toan.lap_tuyen_a_sao import LapTuyenASao
from thuat_toan.phan_nhiem_ga import PhanNhiemGA
from thuat_toan.q_learning import ChonXeTheoQ
from thuat_toan.quan_ly_nut_giao import QuanLyNutGiao
from thuat_toan.nhuong_diem_lay import NhuongDiemLay


def _khoang_cach_binh_phuong(diem, hop):
    x, y = diem
    trai, duoi, phai, tren = hop
    return max(trai - x, 0, x - phai) ** 2 + max(duoi - y, 0, y - tren) ** 2


def _chieu_len_doan(diem, goc, dx, dy, do_dai):
    x, y = diem[0] - goc[0], diem[1] - goc[1]
    return (x * dx + y * dy) / do_dai, abs(x * dy - y * dx) / do_dai


@dataclass
class _TienDoXe:
    o_hien_tai: tuple
    giai_doan: str = "cho"
    o_dich: tuple | None = None
    luc_xong: float = 0.0
    cac_luot_qua: deque = field(default_factory=deque)
    diem_lay_giu: str | None = None
    luc_bi_chan: float | None = None
    luc_thu_lai: float = 0.0
    diem_bat_dau_lui: tuple | None = None
    o_trung_gian: tuple | None = None
    diem_chan: tuple = ()
    cho_loi_thong: bool = False
    tram_dang_roi: str | None = None
    o_cho_lay: tuple | None = None
    o_cho_tram: tuple | None = None
    da_vao_o_cho_tram: bool = False
    cho_nhuong_o: bool = False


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
    HUONG_DO_RAD = pi
    GIAY_LAY = 0.70
    GIAY_GIAO = 1.05

    def __init__(self, ban_do, bo_chon_q, so_xe_day=None, hat_giong=7, so_xe=4):
        self.ban_do = ban_do
        self.lap_tuyen = LapTuyenASao(ban_do)
        self.dieu_khien = FuzzyDWA()
        self.phan_nhiem = PhanNhiemGA(
            self.lap_tuyen, hat_giong=hat_giong, giay_lay_hang=self.GIAY_LAY, giay_giao_hang=self.GIAY_GIAO,
        )
        self.quan_ly_nut = QuanLyNutGiao(ban_do, bo_chon_q)
        self.lidar = LidarMoPhong(ban_do)
        self.cac_don = {}
        self.cac_xe = {}
        self.lich_theo_xe = {}
        self.cac_tia_theo_xe = {}
        self._tien_do = {}
        self._bai_do = {}
        self._diem_lay = {d["ma"]: tuple(d["tam_o"]) for d in ban_do.khu_lay_hang["cac_diem"]}
        self._tram_giao = {t["ma"]: t for t in ban_do.khu_giao_hang["cac_tram"]}
        self._o_loi_ra_lay = {}
        self._giu_diem_lay = {}
        self._giu_tram = {}
        self._hang_cho_tram = {tram["ma"]: [] for tram in ban_do.khu_giao_hang["cac_tram"]}
        self._giu_o_cho_tram = {tram["ma"]: {} for tram in ban_do.khu_giao_hang["cac_tram"]}
        self.kenh_lien_lac = KenhLienLac()
        self.nhuong_diem_lay = {}
        self._can_phan_nhiem = False
        self._da_cong_bo = set()
        self._so_nhip = 0
        self.luc_giay = 0.0
        self.cac_luot_cap_quyen = []
        self.cac_hop_them_met = []

        cac_cho_do = ban_do.bai_do["cac_cho_do"]
        if type(so_xe) is not int or not 1 <= so_xe <= len(cac_cho_do):
            raise ValueError("Số robot phải nằm trong giới hạn của bãi đỗ.")
        for cho in cac_cho_do[:so_xe]:
            ma = cho["ma_xe"]
            o = tuple(cho["o_xuat_phat"])
            self.cac_xe[ma] = Robot(ma, ban_do.tam_o_sang_met(o), huong_rad=self.HUONG_DO_RAD)
            self._tien_do[ma] = _TienDoXe(o)
            self._bai_do[ma] = cho
            self.lich_theo_xe[ma] = deque()
            self.nhuong_diem_lay[ma] = NhuongDiemLay(ma)

        canh = ban_do.canh_o_met
        self._rong_met = ban_do.so_cot * canh
        self._cao_met = ban_do.so_hang * canh
        self._hop_nut = {}
        for nut in ban_do.giao_thong["nut_giao"]:
            x, y = nut["o_goc"]
            self._hop_nut[nut["ma"]] = x * canh, y * canh, (x + nut["rong"]) * canh, (y + nut["cao"]) * canh
        self.cac_xe_day = self._tao_xe_day(so_xe_day, Random(hat_giong))

    @classmethod
    def doc_du_lieu(cls, thu_muc=None, so_xe_day=None, hat_giong=7, so_xe=4):
        thu_muc = Path(thu_muc) if thu_muc is not None else Path(__file__).resolve().parents[1] / "du_lieu"
        ban_do = BanDoKho.doc_tu_json(thu_muc / "ban_do.json", hat_giong)
        bo_chon_q = ChonXeTheoQ.doc(thu_muc / "bang_q.json", hat_giong)
        return cls(ban_do, bo_chon_q, so_xe_day, hat_giong, so_xe)

    @property
    def so_don_da_giao(self):
        return sum(don.luc_giao_xong_giay is not None for don in self.cac_don.values())

    @property
    def da_xong(self):
        return (self.so_don_da_giao == len(self.cac_don)
                and all(td.giai_doan == "cho" and self._dang_o_bai(ma, td.o_hien_tai)
                        for ma, td in self._tien_do.items()))

    def _dang_o_bai(self, ma, o):
        cho = self._bai_do[ma]
        return o in (tuple(cho["o_dung"]), tuple(cho["o_xuat_phat"]))

    def them_don(self, don):
        if don.ma_don in self.cac_don:
            raise ValueError(f"Trùng mã đơn {don.ma_don}.")
        if don.ma_diem_lay not in self._diem_lay or don.ma_tram_giao not in self._tram_giao:
            raise ValueError(f"Điểm lấy hoặc trạm giao của {don.ma_don} không tồn tại.")
        if not don.co_the_phan_lai():
            raise ValueError("Chỉ nhận đơn chưa bắt đầu.")
        self.cac_don[don.ma_don] = don

    def xe_giu_tram(self, ma_tram):
        return self._giu_tram.get(ma_tram)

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
        """Chạy một nhịp 0,1 giây và cập nhật toàn bộ xe cùng lúc."""
        for don in self.cac_don.values():
            if don.luc_tao_giay <= self.luc_giay and don.ma_don not in self._da_cong_bo:
                self._da_cong_bo.add(don.ma_don)
                self._can_phan_nhiem = True
        if self._can_phan_nhiem:
            self._cap_nhat_phan_nhiem()
        self._cap_nhat_lien_lac()

        cac_diem_bam = {}
        for xe in self.cac_xe.values():
            self._cap_nhat_cong_viec(xe)
            ma = xe.ma_xe
            cac_diem_bam[ma] = self._diem_bam_tiep_theo(xe)
            cac_luot = self._tien_do[ma].cac_luot_qua
            if cac_luot:
                self.quan_ly_nut.xin_quyen(ma, cac_luot[0], xe.vi_tri_met, self.luc_giay)

        vua_cap = self.quan_ly_nut.cap_quyen(self.luc_giay, self._loi_ra_con_trong)
        if vua_cap:
            self.cac_luot_cap_quyen.append((self.luc_giay, vua_cap))
        self._di_chuyen(cac_diem_bam)
        self._so_nhip += 1
        self.luc_giay = round(self._so_nhip * self.BUOC_GIAY, 8)

    def _cap_nhat_phan_nhiem(self):
        cac_moc = []
        for ma, xe in self.cac_xe.items():
            td = self._tien_do[ma]
            o = td.o_hien_tai
            giay_con = 0.0
            don = xe.don_hang_hien_tai
            if don is not None:
                tram = self._tram_giao[don.ma_tram_giao]
                o = td.o_dich if td.giai_doan == "roi_tram" else tuple(tram["o_goc_thoat"])
                cac_dich = {
                    "den_cho_lay": (self._diem_lay[don.ma_diem_lay], tram["o_goc_giao"], o),
                    "cho_diem_lay": (self._diem_lay[don.ma_diem_lay], tram["o_goc_giao"], o),
                    "den_lay": (self._diem_lay[don.ma_diem_lay], tram["o_goc_giao"], o),
                    "lay": (tram["o_goc_giao"], o),
                    "cho_tram": (tram["o_goc_giao"], o),
                    "den_o_cho_tram": (tram["o_goc_giao"], o),
                    "vao_tram": (tram["o_goc_giao"], o),
                    "giao": (o,),
                    "roi_tram": (o,),
                }[td.giai_doan]
                giay_con = self._uoc_tinh_giay_con(xe, td, cac_dich)
                if td.giai_doan in ("den_cho_lay", "cho_diem_lay", "den_lay", "lay"):
                    giay_con += max(0, td.luc_xong - self.luc_giay) if td.giai_doan == "lay" else self.GIAY_LAY
                if don.luc_giao_xong_giay is None:
                    giay_con += (max(0, td.luc_xong - self.luc_giay) if td.giai_doan == "giao" else self.GIAY_GIAO)
            elif td.giai_doan in ("ve_bai", "roi_tram"):
                o = td.o_dich
                giay_con = self._uoc_tinh_giay_con(xe, td, (o,))
            cac_moc.append({"ma_xe": ma, "o_bat_dau": o, "luc_ranh_giay": self.luc_giay + giay_con})

        ket_qua = self.phan_nhiem.phan_nhiem(self.cac_don.values(), cac_moc, self.luc_giay)
        if ket_qua is not None:
            for ma, lich in ket_qua["phan_cong"].items():
                self.lich_theo_xe[ma] = deque(lich)
                for ma_don in lich:
                    self.cac_don[ma_don].phan_cong(ma)
        self._can_phan_nhiem = False

    def _uoc_tinh_giay_con(self, xe, td, cac_dich):
        cac_diem = [xe.vi_tri_met, *xe.tuyen_duong_met[xe.chi_so_diem_bam:]]
        do_dai = sum(dist(a, b) for a, b in zip(cac_diem, cac_diem[1:]))
        dau = td.o_dich if td.o_dich is not None else td.o_hien_tai
        for dich in cac_dich:
            if tuple(dich) != dau:
                tuyen = self.lap_tuyen.tim_duong(dau, dich)
                if tuyen is None:
                    return 1e6
                do_dai += tuyen["quang_duong_met"]
            dau = tuple(dich)
        return do_dai / self.phan_nhiem.van_toc_uoc_tinh_m_s

    def _dat_tuyen(self, xe, o_dich, giai_doan, o_trung_gian=None, o_cam_them=(), o_bat_dau=None):
        ma = xe.ma_xe
        td = self._tien_do[ma]
        cac_dich = [o_dich] if o_trung_gian is None else [o_trung_gian, o_dich]
        tuyen = {"cac_o": [], "cac_diem_met": []}
        dau = td.o_hien_tai if o_bat_dau is None else tuple(o_bat_dau)
        for dich in cac_dich:
            chang = self.lap_tuyen.tim_duong(dau, dich, o_cam_them=o_cam_them)
            if chang is None:
                raise RuntimeError(f"{ma}: {dau} -> {dich}")
            bat_dau = 1 if tuyen["cac_o"] else 0
            for khoa in tuyen:
                tuyen[khoa].extend(chang[khoa][bat_dau:])
            dau = tuple(dich)
        td.cac_luot_qua = deque(self.quan_ly_nut.cac_luot_qua(tuyen))
        td.o_dich = tuple(o_dich)
        td.o_trung_gian = tuple(o_trung_gian) if o_trung_gian is not None else None
        td.luc_bi_chan = None
        td.luc_thu_lai = 0.0
        td.diem_bat_dau_lui = None
        td.diem_chan = ()
        td.cho_loi_thong = False
        td.cho_nhuong_o = False
        td.giai_doan = giai_doan
        xe.dat_tuyen_duong(tuyen["cac_diem_met"])

    def _diem_roi_tram(self, xe, tram):
        """Chon diem dung sau loi ra, tranh o dang co xe dung."""
        dich = tuple(tram["o_goc_thoat"])
        xe_dung = [khac for khac in self.cac_xe.values()
                   if khac is not xe and self._tien_do[khac.ma_xe].giai_doan == "cho"]
        canh = self.ban_do.canh_o_met
        o_cam = {tuple(floor(v / canh) for v in khac.vi_tri_met) for khac in xe_dung}
        tam = self.ban_do.tam_o_sang_met(dich)
        if all(dist(tam, khac.vi_tri_met) >= 0.60 for khac in xe_dung):
            return dich, ()
        cot, hang = dich
        cac_o = [(cot + dx, hang + dy) for dx in range(-2, 3) for dy in range(-2, 3)
                 if 0 < abs(dx) + abs(dy) <= 2]
        for o in sorted(cac_o, key=lambda o: (dist(tam, self.ban_do.tam_o_sang_met(o)), o)):
            if not self.ban_do.o_duoc_dat_vat_can(o):
                continue
            tam_o = self.ban_do.tam_o_sang_met(o)
            if any(dist(tam_o, khac.vi_tri_met) < 0.70 for khac in xe_dung):
                continue
            if any(_khoang_cach_binh_phuong(tam_o, hop) < 0.35 ** 2
                   for hop in self.cac_hop_them_met):
                continue
            dau = self._tien_do[xe.ma_xe].o_hien_tai
            if self.lap_tuyen.tim_duong(dau, o, o_cam_them=o_cam) is not None:
                return o, o_cam
        return dich, ()

    def _hop_diem_lay(self, diem):
        x, y = self._diem_lay[diem]
        canh = self.ban_do.canh_o_met
        return (floor(x) * canh, floor(y) * canh,
                (ceil(x) + 1) * canh, (ceil(y) + 1) * canh)

    def _chon_o_cho_lay(self, xe, diem, dau=None):
        """Dừng trước vùng lấy, đủ quãng hãm và không nằm trong nút giao."""
        dau = self._tien_do[xe.ma_xe].o_hien_tai if dau is None else dau
        bo = self.nhuong_diem_lay[xe.ma_xe]
        cac_cho_khac = [t.o_cho for t in bo.cac_ban_tin()
                        if t.diem_lay == diem and t.o_cho is not None
                        and self.luc_giay - t.luc_gui <= bo.HAN_TIN]
        tam_lay = self.ban_do.tam_o_sang_met(self._diem_lay[diem])
        hop = self._hop_diem_lay(diem)
        r = xe.ban_kinh_met + xe.khoang_ho_an_toan_met
        cam = self._o_cam_den_cho(diem) | set(cac_cho_khac)
        vat_can = self.ban_do.cac_hop_vat_can_met + self.cac_hop_them_met
        tam_khac = [self.ban_do.tam_o_sang_met(o) for o in cac_cho_khac]
        duong = self.lap_tuyen.tim_duong(dau, self._diem_lay[diem])
        if duong is None:
            return None
        # Ưu tiên ô trên tuyến đến, sau đó xét ô lân cận có đường đi tới kệ.
        tren_tuyen = set(duong['cac_o'])
        if diem not in self._o_loi_ra_lay:
            loi_ra = set()
            for tram in self._tram_giao.values():
                chang = self.lap_tuyen.tim_duong(self._diem_lay[diem], tram["o_goc_giao"])
                if chang:
                    loi_ra.update(chang["cac_o"][:4])
            self._o_loi_ra_lay[diem] = loi_ra
        ung_vien = []
        for x in range(self.ban_do.so_cot):
            for y in range(self.ban_do.so_hang):
                o = (x, y)
                tam = self.ban_do.tam_o_sang_met(o)
                dai = dist(tam, tam_lay)
                if (not 1.5 <= dai <= 6.0 or not self.ban_do.o_duoc_dat_vat_can(o)
                        or o in self._o_loi_ra_lay[diem]):
                    continue
                if (_khoang_cach_binh_phuong(tam, hop) < (r + 0.1) ** 2
                        or any(dist(tam, t) < 1.0 for t in tam_khac)
                        or any(_khoang_cach_binh_phuong(tam, h) < r ** 2 for h in vat_can)
                        or any(_khoang_cach_binh_phuong(tam, xd.hop()) <= r ** 2
                               for xd in self.cac_xe_day)):
                    continue
                ung_vien.append((o not in tren_tuyen, dai, dist(tam, xe.vi_tri_met), o))
        for _, _, _, o in sorted(ung_vien):
            if (self.lap_tuyen.tim_duong(dau, o, o_cam_them=cam)
                    and self.lap_tuyen.tim_duong(o, self._diem_lay[diem])):
                return o
        return None

    def _o_cam_den_cho(self, diem):
        x, y = self._diem_lay[diem]
        return {(i, j) for i in (floor(x), ceil(x)) for j in (floor(y), ceil(y))}

    def _doi_o_cho_bi_trung(self, xe, bo):
        td = self._tien_do[xe.ma_xe]
        td.cho_nhuong_o = False
        if td.giai_doan not in ("den_cho_lay", "cho_diem_lay") or bo.o_cho is None:
            return
        tam = self.ban_do.tam_o_sang_met(bo.o_cho)
        if not bo.nhuong_o_cho(tam, self.luc_giay):
            return
        # Không đổi tuyến giữa nút khi xe còn đang giữ quyền qua nút.
        if any(self.quan_ly_nut.co_quyen(xe.ma_xe, luot.ma_nut) for luot in td.cac_luot_qua):
            return
        dau = tuple(floor(v / self.ban_do.canh_o_met) for v in xe.vi_tri_met)
        moi = self._chon_o_cho_lay(xe, bo.diem_lay, dau)
        if moi is None or moi == bo.o_cho:
            td.cho_nhuong_o = dist(xe.vi_tri_met, tam) < 1.0
            bo.san_sang = False
            return
        self.quan_ly_nut.huy_yeu_cau(xe.ma_xe)
        self._dat_tuyen(xe, moi, "den_cho_lay", o_bat_dau=dau, o_cam_them=self._o_cam_den_cho(bo.diem_lay))
        td.o_cho_lay = moi
        bo.bat_dau(bo.diem_lay, bo.phien, moi)

    def _loi_vao_lay_khong_co_xe_cho(self, xe, bo):
        """Không cấp quyền cho xe phía sau nếu xe chờ khác còn ở phía trước."""
        tuyen = self.lap_tuyen.tim_duong(self._tien_do[xe.ma_xe].o_hien_tai,
                                       self._diem_lay[bo.diem_lay])
        if tuyen is None:
            return False
        for tin in bo.cac_ban_tin():
            if tin.trang_thai not in bo.CAC_TRANG_THAI_CHO:
                continue
            for a, b in zip(tuyen['cac_diem_met'], tuyen['cac_diem_met'][1:]):
                dai = dist(a, b)
                doc, ngang = _chieu_len_doan(tin.vi_tri, a, b[0] - a[0], b[1] - a[1], dai)
                if 0 < doc <= dai and ngang < 0.65:
                    return False
        return True

    def _cap_nhat_lien_lac(self):
        for ma, xe in self.cac_xe.items():
            bo, td = self.nhuong_diem_lay[ma], self._tien_do[ma]
            bo.vi_tri = xe.vi_tri_met
            if td.diem_lay_giu is not None and td.giai_doan not in ("den_lay", "lay"):
                r = xe.ban_kinh_met + xe.khoang_ho_an_toan_met
                if _khoang_cach_binh_phuong(xe.vi_tri_met, self._hop_diem_lay(td.diem_lay_giu)) >= r ** 2:
                    self._giu_diem_lay.pop(td.diem_lay_giu)
                    td.diem_lay_giu = None
                    bo.doi_trang_thai("DA_RA", self.luc_giay)
            gan_diem = (bo.diem_lay is not None
                        and dist(xe.vi_tri_met, self.ban_do.tam_o_sang_met(self._diem_lay[bo.diem_lay])) <= bo.TAM_LIEN_LAC)
            self.kenh_lien_lac.dang_ky(ma, bo.diem_lay if gan_diem else None)
            if gan_diem:
                tin = bo.tao_tin(self.luc_giay)
                if tin is not None:
                    self.kenh_lien_lac.gui(tin)
        self.kenh_lien_lac.chuyen_tin()
        for ma, bo in self.nhuong_diem_lay.items():
            bo.nhan(self.kenh_lien_lac.nhan(ma))
        for ma, bo in self.nhuong_diem_lay.items():
            xe, td = self.cac_xe[ma], self._tien_do[ma]
            self._doi_o_cho_bi_trung(xe, bo)
            bo.san_sang = (td.giai_doan == "cho_diem_lay" and not td.cho_nhuong_o
                           and self._loi_vao_lay_khong_co_xe_cho(xe, bo))
            bo.cap_nhat_bieu_quyet(self.luc_giay)

    def _nhan_don_ke_tiep(self, xe):
        ma = xe.ma_xe
        lich = self.lich_theo_xe[ma]
        if not lich:
            return False
        don = self.cac_don[lich[0]]
        diem = don.ma_diem_lay
        o_cho = self._chon_o_cho_lay(xe, diem)
        if o_cho is None:
            return False
        xe.nhan_don(don)
        don.bat_dau(ma, self.luc_giay)
        lich.popleft()
        self._tien_do[ma].o_cho_lay = o_cho
        self.nhuong_diem_lay[ma].bat_dau(diem, don.ma_don, o_cho)
        self._dat_tuyen(xe, o_cho, "den_cho_lay", o_cam_them=self._o_cam_den_cho(diem))
        return True

    def _bat_dau_ve_bai(self, xe):
        """Xe hết đơn tự về bãi, không chờ các xe khác đỗ xong."""
        ma = xe.ma_xe
        if xe.don_hang_hien_tai is not None or self.lich_theo_xe[ma]:
            return False
        if self._dang_o_bai(ma, self._tien_do[ma].o_hien_tai):
            return False
        self._dat_tuyen(xe, self._bai_do[ma]["o_dung"], "ve_bai")
        return True

    def _giai_phong_tram_da_roi(self, xe, td):
        ma_tram = td.tram_dang_roi
        if ma_tram is None:
            return
        cot, hang = self._tram_giao[ma_tram]["o_goc_giao"]
        rong, cao = self.ban_do.khu_giao_hang["kich_thuoc_vung_o"]
        canh = self.ban_do.canh_o_met
        hop_tram = (cot * canh, hang * canh, (cot + rong) * canh, (hang + cao) * canh)
        khoang_an_toan = xe.ban_kinh_met + xe.khoang_ho_an_toan_met
        if _khoang_cach_binh_phuong(xe.vi_tri_met, hop_tram) >= khoang_an_toan ** 2:
            self._giu_tram.pop(ma_tram)
            td.tram_dang_roi = None

    def _giai_phong_o_cho_tram(self, xe, td):
        if td.o_cho_tram is None or not td.da_vao_o_cho_tram:
            return
        cot, hang = td.o_cho_tram
        canh = self.ban_do.canh_o_met
        hop = (cot * canh, hang * canh, (cot + 1) * canh, (hang + 1) * canh)
        if _khoang_cach_binh_phuong(xe.vi_tri_met, hop) > xe.ban_kinh_met ** 2:
            tram = xe.don_hang_hien_tai.ma_tram_giao
            self._giu_o_cho_tram[tram].pop(td.o_cho_tram, None)
            td.o_cho_tram = None
            td.da_vao_o_cho_tram = False

    def _chon_o_cho_tram(self, xe, ma_tram):
        canh = self.ban_do.canh_o_met
        dau = tuple(floor(v / canh) for v in xe.vi_tri_met)
        ung_vien = []
        for o in self.lap_tuyen.cac_o_cho_tram(ma_tram):
            if o in self._giu_o_cho_tram[ma_tram]:
                continue
            tuyen = self.lap_tuyen.tim_duong(dau, o)
            if tuyen is not None:
                ung_vien.append((tuyen["quang_duong_met"], o))
        return None if not ung_vien else min(ung_vien)[1]

    def _cap_quyen_vao_tram(self, xe):
        ma = xe.ma_xe
        td = self._tien_do[ma]
        ma_tram = xe.don_hang_hien_tai.ma_tram_giao
        hang = self._hang_cho_tram[ma_tram]
        if ma_tram in self._giu_tram or not hang or hang[0] != ma:
            return False
        if (any(self.quan_ly_nut.co_quyen(ma, luot.ma_nut) for luot in td.cac_luot_qua)
                or any(_khoang_cach_binh_phuong(xe.vi_tri_met, hop) <= xe.ban_kinh_met ** 2
                       for hop in self._hop_nut.values())):
            return False
        dau = tuple(floor(v / self.ban_do.canh_o_met) for v in xe.vi_tri_met)
        self._dat_tuyen(xe, self._tram_giao[ma_tram]["o_goc_giao"], "vao_tram", o_bat_dau=dau)
        hang.pop(0)
        self._giu_tram[ma_tram] = ma
        if td.o_cho_tram is not None and not td.da_vao_o_cho_tram:
            self._giu_o_cho_tram[ma_tram].pop(td.o_cho_tram, None)
            td.o_cho_tram = None
        return True

    def _di_den_o_cho_tram(self, xe):
        ma = xe.ma_xe
        td = self._tien_do[ma]
        ma_tram = xe.don_hang_hien_tai.ma_tram_giao
        if td.o_cho_tram is not None:
            return
        o_cho = self._chon_o_cho_tram(xe, ma_tram)
        if o_cho is None:
            return
        td.o_cho_tram = o_cho
        td.da_vao_o_cho_tram = False
        self._giu_o_cho_tram[ma_tram][o_cho] = ma
        dau = tuple(floor(v / self.ban_do.canh_o_met) for v in xe.vi_tri_met)
        self._dat_tuyen(xe, o_cho, "den_o_cho_tram", o_bat_dau=dau)

    def _cap_nhat_cong_viec(self, xe):
        ma = xe.ma_xe
        td = self._tien_do[ma]
        giai_doan = td.giai_doan
        don = xe.don_hang_hien_tai
        self._giai_phong_tram_da_roi(xe, td)
        self._giai_phong_o_cho_tram(xe, td)

        if giai_doan == "cho":
            if not self._nhan_don_ke_tiep(xe):
                self._bat_dau_ve_bai(xe)
            return

        if giai_doan == "cho_diem_lay":
            bo = self.nhuong_diem_lay[ma]
            if bo.duoc_vao(self.luc_giay) and don.ma_diem_lay not in self._giu_diem_lay:
                self._giu_diem_lay[don.ma_diem_lay] = ma
                td.diem_lay_giu = don.ma_diem_lay
                td.o_cho_lay = None
                bo.doi_trang_thai("VAO", self.luc_giay)
                self._dat_tuyen(xe, self._diem_lay[don.ma_diem_lay], "den_lay")
            return

        if giai_doan == "canh_huong_do":
            if abs(self._goc_con_lai_khi_do(xe)) < 1e-6:
                td.giai_doan = "cho"
            return

        if giai_doan in ("lay", "giao"):
            if self.luc_giay < td.luc_xong:
                return
            if giai_doan == "giao":
                don.xac_nhan_giao_hang(self.luc_giay)
                xe.xac_nhan_giao_hang()
                td.tram_dang_roi = don.ma_tram_giao
                xe.roi_tram_xong()
                if self._nhan_don_ke_tiep(xe) or self._bat_dau_ve_bai(xe):
                    return
                tram = self._tram_giao[don.ma_tram_giao]
                dich, o_cam = self._diem_roi_tram(xe, tram)
                self._dat_tuyen(xe, dich, "roi_tram", o_cam_them=o_cam)
                return
            don.xac_nhan_lay_hang(self.luc_giay)
            xe.xac_nhan_lay_hang()
            self.nhuong_diem_lay[ma].doi_trang_thai("RA", self.luc_giay)
            td.giai_doan = giai_doan = "cho_tram"

        if giai_doan == "cho_tram":
            ma_tram = don.ma_tram_giao
            if ma not in self._hang_cho_tram[ma_tram]:
                self._hang_cho_tram[ma_tram].append(ma)
            if self._cap_quyen_vao_tram(xe):
                return
            self._di_den_o_cho_tram(xe)
            return

        if giai_doan == "den_o_cho_tram":
            ma_tram = don.ma_tram_giao
            if self._cap_quyen_vao_tram(xe):
                return
            if self._diem_bam_tiep_theo(xe) is not None or td.cac_luot_qua:
                return

        if self._diem_bam_tiep_theo(xe) is not None or td.cac_luot_qua:
            return
        td.o_hien_tai, td.o_dich = td.o_dich, None
        if giai_doan == "den_cho_lay":
            td.giai_doan = "cho_diem_lay"
            self.nhuong_diem_lay[ma].doi_trang_thai("XIN_VAO", self.luc_giay)
        elif giai_doan == "den_lay":
            td.giai_doan = "lay"
            self.nhuong_diem_lay[ma].doi_trang_thai("LAY", self.luc_giay)
            td.luc_xong = self.luc_giay + self.GIAY_LAY
        elif giai_doan == "vao_tram":
            td.giai_doan = "giao"
            td.luc_xong = self.luc_giay + self.GIAY_GIAO
        elif giai_doan == "den_o_cho_tram":
            td.giai_doan = "cho_tram"
            td.da_vao_o_cho_tram = True
        elif giai_doan == "roi_tram":
            td.giai_doan = "cho"
        elif giai_doan == "ve_bai":
            td.giai_doan = "canh_huong_do"

    def _loi_ra_con_trong(self, ma, luot):
        diem_ra = luot.cac_diem_met[-1]
        return (all(xe.ma_xe == ma or dist(xe.vi_tri_met, diem_ra) >= 0.60 for xe in self.cac_xe.values())
                and all(_khoang_cach_binh_phuong(diem_ra, hop) >= 0.35 ** 2
                        for hop in self.cac_hop_them_met + [xe_day.hop() for xe_day in self.cac_xe_day]))

    def _diem_bam_tiep_theo(self, xe):
        cac_diem = xe.tuyen_duong_met
        while xe.chi_so_diem_bam < len(cac_diem):
            i = xe.chi_so_diem_bam
            diem = cac_diem[i]
            nguong_den = (0.02 if self._tien_do[xe.ma_xe].giai_doan == "den_o_cho_tram"
                          and i == len(cac_diem) - 1 else 0.10)
            da_toi = dist(xe.vi_tri_met, diem) <= nguong_den
            if not da_toi and 0 < i < len(cac_diem) - 1:
                truoc, sau = cac_diem[i - 1], cac_diem[i + 1]
                dx, dy = diem[0] - truoc[0], diem[1] - truoc[1]
                sx, sy = sau[0] - diem[0], sau[1] - diem[1]
                doc_vao, ngang_vao = _chieu_len_doan(xe.vi_tri_met, diem, dx, dy, dist(truoc, diem))
                o = tuple(round(v / self.ban_do.canh_o_met - 0.5) for v in diem)
                trong_khu_ke = self.ban_do.quy_tac_tai_o(o) == "bam_phai"
                if dx * sy == dy * sx:
                    nguong_lech = 0.18 if trong_khu_ke else 0.75
                    da_toi = (dx * sx + dy * sy > 0 and doc_vao >= 0 and ngang_vao <= nguong_lech
                              and i < self._gioi_han_bam(xe))
                else:
                    do_dai_ra = dist(diem, sau)
                    doc_ra, ngang_ra = _chieu_len_doan(xe.vi_tri_met, diem, sx, sy, do_dai_ra)
                    nguong_lech = 0.12 if trong_khu_ke else 0.18
                    # Xe đã vào phần đầu đoạn ra thì tiếp tục đi, kể cả khi lệch khỏi tâm góc.
                    da_toi = (0 <= doc_ra <= do_dai_ra and ngang_ra <= nguong_lech
                              and (doc_vao >= 0 or doc_ra >= nguong_lech))
            if not da_toi:
                return diem
            xe.chi_so_diem_bam += 1
        return None

    def _gioi_han_bam(self, xe):
        cac_luot = self._tien_do[xe.ma_xe].cac_luot_qua
        if cac_luot and not self.quan_ly_nut.co_quyen(xe.ma_xe, cac_luot[0].ma_nut):
            return cac_luot[0].chi_so_vao - 1
        return len(xe.tuyen_duong_met) - 1

    def _diem_dieu_khien(self, xe, diem):
        if diem is None:
            return None, (), None
        i = xe.chi_so_diem_bam
        cac_diem = xe.tuyen_duong_met
        gioi_han = self._gioi_han_bam(xe)
        if i > gioi_han:
            return cac_diem[gioi_han], (), None
        if i == 0:
            return diem, (), None

        dau = cac_diem[i - 1]
        dx, dy = diem[0] - dau[0], diem[1] - dau[1]
        do_dai = dist(dau, diem)
        doc_vao, do_lech = _chieu_len_doan(xe.vi_tri_met, dau, dx, dy, do_dai)
        j = i
        goc_sap_toi = None
        diem_ra_goc = None
        while j < gioi_han:
            hien_tai, sau = cac_diem[j:j + 2]
            sx, sy = sau[0] - hien_tai[0], sau[1] - hien_tai[1]
            tich = dx * sx + dy * sy
            tich_cheo = dx * sy - dy * sx
            if tich_cheo != 0 or tich <= 0:
                doc, _ = _chieu_len_doan(xe.vi_tri_met, hien_tai, dx, dy, do_dai)
                goc_sap_toi = (atan2(abs(tich_cheo), tich), max(0.0, -doc))
                diem_ra_goc = sau
                break
            j += 1

        # Điểm nhìn trước chạy liên tục theo hình chiếu của xe trên đoạn A*.
        cuoi = cac_diem[j]
        khoang_nhin = max(0.65, 1.12 - 1.25 * do_lech)
        vi_tri_doc = min(dist(dau, cuoi), max(0.0, doc_vao + khoang_nhin))
        diem_nhin_truoc = (dau[0] + vi_tri_doc * dx / do_dai, dau[1] + vi_tri_doc * dy / do_dai)
        tuyen_tham_chieu = (dau, cuoi)
        if diem_ra_goc is not None:
            tuyen_tham_chieu += (diem_ra_goc,)
            if abs(goc_sap_toi[0] - pi / 2) < 0.01:
                # Dua diem nhin qua goc dan dan de xe co the vua tien vua re.
                buoc_ra = max(0.0, 0.45 - goc_sap_toi[1])
                do_dai_ra = dist(cuoi, diem_ra_goc)
                ty_le = min(1.0, buoc_ra / do_dai_ra)
                if ty_le > 0:
                    diem_nhin_truoc = tuple(a + ty_le * (b - a) for a, b in zip(cuoi, diem_ra_goc))
        return diem_nhin_truoc, tuyen_tham_chieu, goc_sap_toi

    def _tim_lai_tuyen(self, xe, td, diem_can, duoc_phep):
        canh = self.ban_do.canh_o_met
        dau = tuple(floor(v / canh) for v in xe.vi_tri_met)
        tam = self.ban_do.tam_o_sang_met(dau)
        r = xe.ban_kinh_met + xe.khoang_ho_an_toan_met
        # Chỉ dùng các điểm vật cản từ lần quét LiDAR của xe.
        if not self.dieu_khien._doan_duong_trong(xe.vi_tri_met, tam, diem_can, r, duoc_phep):
            return False
        o_can = set()
        for x, y in (*diem_can, *td.diem_chan):
            cot, hang = floor(x / canh), floor(y / canh)
            o_can.add((cot, hang))
            for i in range(cot - 1, cot + 2):
                for j in range(hang - 1, hang + 2):
                    o = i, j
                    if dist((x, y), self.ban_do.tam_o_sang_met(o)) < r:
                        o_can.add(o)
        if td.giai_doan == "den_cho_lay":
            o_can.update(self._o_cam_den_cho(xe.don_hang_hien_tai.ma_diem_lay))
        o_can.discard(dau)
        diem_cu = xe.tuyen_duong_met[xe.chi_so_diem_bam:]
        trung_gian = td.o_trung_gian
        if trung_gian is not None and self.ban_do.tam_o_sang_met(trung_gian) not in diem_cu:
            trung_gian = None
        dich = trung_gian if trung_gian is not None else td.o_dich
        tuyen = self.lap_tuyen.tim_duong(dau, dich, o_cam_them=o_can)
        if tuyen is None:
            return False
        if trung_gian is not None:
            tiep = self.lap_tuyen.tim_duong(trung_gian, td.o_dich, o_cam_them=o_can)
            if tiep is None:
                return False
            for khoa in ("cac_o", "cac_diem_met"):
                tuyen[khoa].extend(tiep[khoa][1:])
        if tuyen["cac_diem_met"][1:] == diem_cu or (diem_cu and tuyen["cac_diem_met"] == diem_cu):
            return False
        self.quan_ly_nut.huy_yeu_cau(xe.ma_xe)
        td.cac_luot_qua = deque(self.quan_ly_nut.cac_luot_qua(tuyen))
        xe.dat_tuyen_duong(tuyen["cac_diem_met"])
        td.luc_bi_chan = None
        td.diem_bat_dau_lui = None
        td.diem_chan = ()
        td.cho_loi_thong = False
        self.dieu_khien._cac_diem_ne.pop(xe.ma_xe, None)
        return True

    def _diem_chan_tuyen(self, xe, diem_can):
        """L?y c?c ?i?m LiDAR n?m trong h?nh lang 1,8 m d?c tuy?n s?p ?i."""
        dau = xe.vi_tri_met
        tam_xet = 1.8
        ban_kinh = xe.ban_kinh_met + xe.khoang_ho_an_toan_met
        diem_chan = set()
        for cuoi in xe.tuyen_duong_met[xe.chi_so_diem_bam:]:
            dai = dist(dau, cuoi)
            if dai < 1e-8:
                continue
            dx, dy = cuoi[0] - dau[0], cuoi[1] - dau[1]
            for diem in diem_can:
                doc, ngang = _chieu_len_doan(diem, dau, dx, dy, dai)
                if 0 <= doc <= min(dai, tam_xet) and ngang < ban_kinh:
                    diem_chan.add(diem)
            tam_xet -= dai
            if tam_xet <= 0:
                break
            dau = cuoi
        return tuple(sorted(diem_chan))

    def _thoat_ket(self, xe, cac_tia, duoc_phep):
        ma = xe.ma_xe
        td = self._tien_do[ma]
        if (td.o_dich is None or self.quan_ly_nut.diem_cho(ma) is not None
                or any(self.quan_ly_nut.co_quyen(ma, luot.ma_nut) for luot in td.cac_luot_qua)):
            td.luc_bi_chan = None
            td.diem_bat_dau_lui = None
            return None
        if abs(xe.van_toc_tien_m_s) > 0.025 and td.diem_bat_dau_lui is None:
            td.luc_bi_chan = None
            return None
        if td.luc_bi_chan is None:
            td.luc_bi_chan = self.luc_giay
        can_cho = self.luc_giay - td.luc_bi_chan < 1.5 or self.luc_giay < td.luc_thu_lai
        if td.diem_bat_dau_lui is None and can_cho and not td.cho_loi_thong:
            return None
        diem_can, _ = self.dieu_khien._du_lieu_lidar(xe, cac_tia)
        diem_can_dong = [diem for diem in diem_can
                         if not any(_khoang_cach_binh_phuong(diem, hop) < 1e-10
                                    for hop in self.ban_do.cac_hop_vat_can_met)]
        if td.diem_bat_dau_lui is None:
            diem_chan = self._diem_chan_tuyen(xe, diem_can_dong)
            # Sau khi l?i, ki?m tra l?i ch? ch?n c? d? n? ?? n?m ngo?i ?i?m nh?n tr??c.
            con_chan = diem_chan or any(dist(cu, moi) < 0.22 for cu in td.diem_chan for moi in diem_can_dong)
            if not con_chan:
                td.diem_chan = ()
                td.cho_loi_thong = False
                return None
            if can_cho:
                xe.diem_nham_met = xe.vi_tri_met
                return 0.0, 0.0
            td.luc_thu_lai = self.luc_giay + 2.5
            if self._tim_lai_tuyen(xe, td, diem_can_dong, duoc_phep):
                xe.diem_nham_met = None
                return 0.0, 0.0
            if td.cho_loi_thong:
                xe.diem_nham_met = xe.vi_tri_met
                return 0.0, 0.0
            td.diem_chan = diem_chan
            td.diem_bat_dau_lui = xe.vi_tri_met
        r = xe.ban_kinh_met + xe.khoang_ho_an_toan_met
        vi_tri = xe.vi_tri_met
        con_lai = 0.45 - dist(vi_tri, td.diem_bat_dau_lui)
        toc_lui = min(0.20, max(0.0, con_lai) / self.BUOC_GIAY)
        sau = xe.du_doan_chuyen_dong(-toc_lui, 0.0, self.BUOC_GIAY)[0]
        if toc_lui > 1e-8 and self.dieu_khien._doan_duong_trong(vi_tri, sau, diem_can, r, duoc_phep):
            xe.diem_nham_met = sau
            return -toc_lui, 0.0
        td.diem_bat_dau_lui = None
        td.luc_bi_chan = self.luc_giay
        td.cho_loi_thong = not self._tim_lai_tuyen(xe, td, diem_can_dong, duoc_phep)
        xe.diem_nham_met = xe.vi_tri_met if td.cho_loi_thong else None
        return 0.0, 0.0

    def _goc_con_lai_khi_do(self, xe):
        goc = self.HUONG_DO_RAD - xe.huong_rad
        return atan2(sin(goc), cos(goc))

    def _di_chuyen(self, cac_diem_bam):
        cac_xe = tuple(self.cac_xe.values())
        hop_xe_day = [xe_day.hop() for xe_day in self.cac_xe_day]
        lenh = {}
        hop_xe_day_du_doan = {}
        for xe in cac_xe:
            ma = xe.ma_xe
            if self._tien_do[ma].cho_nhuong_o:
                xe.diem_nham_met = xe.vi_tri_met
                lenh[ma] = (0.0, 0.0)
                continue
            duoc_phep = self._tao_gioi_han(xe, hop_xe_day_du_doan)
            diem, tuyen_tham_chieu, goc_sap_toi = self._diem_dieu_khien(xe, cac_diem_bam[ma])
            if diem is None:
                xe.diem_nham_met = None
                self.cac_tia_theo_xe.pop(ma, None)
                toc_quay = 0.0
                if self._tien_do[ma].giai_doan == "canh_huong_do":
                    goc = self._goc_con_lai_khi_do(xe)
                    toc_quay = max(-1.0, min(1.0, goc / self.BUOC_GIAY))
                lenh[ma] = (0.0, toc_quay)
                continue
            cac_tia = self.lidar.quet(xe, cac_xe, self.cac_hop_them_met + hop_xe_day)
            self.cac_tia_theo_xe[ma] = cac_tia
            # Giới hạn trên bản đồ giữ đúng 10 cm, kể cả sát vách bãi đỗ.
            ket_qua = self.dieu_khien.dieu_khien(
                xe, diem, cac_tia, self.BUOC_GIAY, tam_duoc_phep=duoc_phep,
                du_phong_lidar_met=0.0, bam_tuyen=True,
                tuyen_tham_chieu=tuyen_tham_chieu, goc_sap_toi=goc_sap_toi,
                vao_bai=(self._tien_do[ma].giai_doan == "ve_bai"
                         and diem == xe.tuyen_duong_met[-1]),
                nguong_den_diem_met=(0.02 if self._tien_do[ma].giai_doan == "den_o_cho_tram"
                                     and diem == xe.tuyen_duong_met[-1] else None),
                khoang_dung_truoc_diem_met=(0.01 if self._tien_do[ma].giai_doan == "den_o_cho_tram"
                                            and diem == xe.tuyen_duong_met[-1] else 0.07),
            )
            xe.diem_nham_met = ket_qua["diem_nham_met"]
            lenh_thoat = self._thoat_ket(xe, cac_tia, duoc_phep) if xe.van_toc_tien_m_s <= 0.025 else None
            if xe.van_toc_tien_m_s > 0.025:
                self._tien_do[ma].luc_bi_chan = None
            lenh[ma] = lenh_thoat or (ket_qua["van_toc_tien_m_s"], ket_qua["van_toc_quay_rad_s"])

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
            if self.quan_ly_nut.cap_nhat_vi_tri(ma, xe.vi_tri_met):
                self._tien_do[ma].cac_luot_qua.popleft()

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

    def _tao_gioi_han(self, xe, hop_xe_day_du_doan):
        khoang_an_toan = xe.ban_kinh_met + xe.khoang_ho_an_toan_met
        nguong = khoang_an_toan ** 2
        x0, y0 = xe.vi_tri_met
        tam_xet = 2.2
        hop_gan = [hop for hop in self.ban_do.cac_hop_vat_can_met + self.cac_hop_them_met
                   if hop[0] <= x0 + tam_xet and hop[2] >= x0 - tam_xet
                   and hop[1] <= y0 + tam_xet and hop[3] >= y0 - tam_xet]
        nut_cam = [hop for ma, hop in self._hop_nut.items()
                   if not self.quan_ly_nut.co_quyen(xe.ma_xe, ma)
                   and _khoang_cach_binh_phuong((x0, y0), hop) <= tam_xet ** 2]

        td = self._tien_do[xe.ma_xe]
        bo = self.nhuong_diem_lay[xe.ma_xe]
        hop_lay_cam = self._hop_diem_lay(bo.diem_lay) if td.giai_doan in ("den_cho_lay", "cho_diem_lay") else None

        def duoc_phep(diem, luc):
            if luc not in hop_xe_day_du_doan:
                hop_xe_day_du_doan[luc] = [xe_day.hop(luc) for xe_day in self.cac_xe_day]
            x, y = diem
            return (khoang_an_toan <= x <= self._rong_met - khoang_an_toan
                    and khoang_an_toan <= y <= self._cao_met - khoang_an_toan
                    and all(_khoang_cach_binh_phuong(diem, hop) >= nguong for hop in hop_gan)
                    and all(_khoang_cach_binh_phuong(diem, hop) > xe.ban_kinh_met ** 2 for hop in nut_cam)
                    and (hop_lay_cam is None or _khoang_cach_binh_phuong(diem, hop_lay_cam) >= nguong)
                    and all(_khoang_cach_binh_phuong(diem, hop) >= nguong
                            for hop in hop_xe_day_du_doan[luc]))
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
                tuyen = self.lap_tuyen.tim_duong(dau, dich, o_cam_them=o_khu_ke)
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


def cac_don_mau(so_don=6):
    cac_diem = ("K1-B", "K2-D", "K3-N", "K4-T", "K5-B", "K6-D")
    return [DonHang(f"DH{i + 1}", cac_diem[i % 6], f"D{i % 6 + 1}", 0 if i < 4 else 20)
            for i in range(so_don)]
