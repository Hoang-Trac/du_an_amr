"""Máy tính quản lý đội xe: đơn hàng, GA, tuyến A* và quyền qua nút."""

from collections import deque
from dataclasses import dataclass, field
from itertools import combinations
from math import atan2, ceil, cos, dist, floor, hypot, isfinite, pi, sin

from .lap_tuyen_a_sao import LapTuyenASao
from .phan_nhiem_ga import PhanNhiemGA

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
    theo_doi_chan_tuyen: dict = field(default_factory=dict)
    luc_bi_chan: float | None = None
    vi_tri_bat_dau_cho: tuple | None = None
    luc_thu_lai: float = 0.0
    diem_bat_dau_lui: tuple | None = None
    o_trung_gian: tuple | None = None
    diem_chan: tuple = ()
    cho_loi_thong: bool = False
    o_cho_lay: tuple | None = None
    o_cho_tram: tuple | None = None
    da_vao_o_cho_tram: bool = False
    tram_dang_roi: str | None = None

class QuanLyDoiXe:
    GIAY_LAY = 0.70
    GIAY_GIAO = 1.05
    HUONG_DO_RAD = pi

    def __init__(self, mo_phong, bo_chon_q, cac_cho_do, hat_giong):
        self.mo_phong = mo_phong
        self.ban_do = ban_do = mo_phong.ban_do
        self.cac_xe = mo_phong.cac_xe
        self.cac_hop_them_met = mo_phong.cac_hop_them_met
        self.lap_tuyen = LapTuyenASao(ban_do)
        self.phan_nhiem = PhanNhiemGA(
            self.lap_tuyen, hat_giong=hat_giong, giay_lay_hang=self.GIAY_LAY,
            giay_giao_hang=self.GIAY_GIAO,
        )
        self.quan_ly_nut = QuanLyNutGiao(ban_do, bo_chon_q)
        self.cac_don = {}
        self.cac_luot_cap_quyen = []
        self.lich_theo_xe = {ma: deque() for ma in self.cac_xe}
        self._bai_do = {cho["ma_xe"]: cho for cho in cac_cho_do}
        self._tien_do = {ma: _TienDoXe(tuple(cho["o_xuat_phat"])) for ma, cho in self._bai_do.items()}
        self._diem_lay = {d["ma"]: tuple(d["tam_o"]) for d in ban_do.khu_lay_hang["cac_diem"]}
        self._uu_tien_trong_ke = {}
        self._giu_diem_lay = {}
        self._hang_cho_lay = {ma: deque() for ma in self._diem_lay}
        khu_ke = ban_do.giao_thong["khu_ke"]
        cot_ke, hang_ke = khu_ke["o_goc"]
        phai_ke, tren_ke = cot_ke + khu_ke["rong"], hang_ke + khu_ke["cao"]
        self._hop_khu_ke = tuple(v * ban_do.canh_o_met for v in (cot_ke, hang_ke, phai_ke, tren_ke))
        self._cac_o_khu_ke = {(x, y) for x in range(cot_ke, phai_ke) for y in range(hang_ke, tren_ke)}
        self._giu_tram = {}
        self._tram_giao = {t["ma"]: t for t in ban_do.khu_giao_hang["cac_tram"]}
        nua_canh_lay = ban_do.khu_lay_hang["canh_o"] * ban_do.canh_o_met / 2
        self._vung_lay = {}
        for ma, diem in self._diem_lay.items():
            x, y = ban_do.tam_o_sang_met(diem)
            self._vung_lay[ma] = (x - nua_canh_lay, y - nua_canh_lay, x + nua_canh_lay, y + nua_canh_lay)
        rong, cao = ban_do.khu_giao_hang["kich_thuoc_vung_o"]
        canh = ban_do.canh_o_met
        self._vung_giao = {}
        for ma, tram in self._tram_giao.items():
            cot, hang = tram["o_goc_giao"]
            self._vung_giao[ma] = (cot * canh, hang * canh, (cot + rong) * canh, (hang + cao) * canh)
        self._o_loi_ra_lay = {}
        self._hang_cho_tram = {ma: deque() for ma in self._tram_giao}
        self._giu_o_cho_tram = {ma: {} for ma in self._tram_giao}
        self._can_phan_nhiem = False
        self._da_cong_bo = set()
        canh = ban_do.canh_o_met
        self._hop_nut = {}
        for nut in ban_do.giao_thong["nut_giao"]:
            x, y = nut["o_goc"]
            self._hop_nut[nut["ma"]] = x * canh, y * canh, (x + nut["rong"]) * canh, (y + nut["cao"]) * canh

    @property
    def luc_giay(self):
        return self.mo_phong.luc_giay

    @property
    def cac_xe_day(self):
        return self.mo_phong.cac_xe_day

    def bat_dau_nhip(self, buoc_giay):
        for don in self.cac_don.values():
            if don.luc_tao_giay <= self.luc_giay and don.ma_don not in self._da_cong_bo:
                self._da_cong_bo.add(don.ma_don)
                self._can_phan_nhiem = True
        if self._can_phan_nhiem:
            self._cap_nhat_phan_nhiem()

        self._xep_luot_trong_ke()

        # Ghi thu tu den cua truoc khi dieu phoi xe vao tram hoac ra cho.
        den_cua = []
        for ma, xe in self.cac_xe.items():
            if self._tien_do[ma].giai_doan != "vao_tram":
                continue
            tram = xe.don_hang_hien_tai.ma_tram_giao
            if _khoang_cach_binh_phuong(xe.vi_tri_met, self._vung_giao[tram]) <= self.ban_do.canh_o_met ** 2:
                den_cua.append((_khoang_cach_binh_phuong(xe.vi_tri_met, self._vung_giao[tram]), ma, tram))
        for _, ma, tram in sorted(den_cua):
            hang = self._hang_cho_tram[tram]
            if self._giu_tram.get(tram) != ma and ma not in hang:
                hang.append(ma)

        for xe in self.cac_xe.values():
            self._cap_nhat_cong_viec(xe)
            cac_luot = self._tien_do[xe.ma_xe].cac_luot_qua
            if cac_luot:
                self.quan_ly_nut.xin_quyen(xe.ma_xe, cac_luot[0], xe.vi_tri_met, self.luc_giay)

        vua_cap = self.quan_ly_nut.cap_quyen(self.luc_giay, self._loi_ra_con_trong)
        if vua_cap:
            self.cac_luot_cap_quyen.append((self.luc_giay, vua_cap))
        self.quan_ly_nut.cong_thoi_gian_cho(buoc_giay)
        return {ma: self._diem_bam_tiep_theo(xe) for ma, xe in self.cac_xe.items()}

    def _xep_luot_trong_ke(self):
        theo_diem = {}
        for ma, xe in self.cac_xe.items():
            if self._tien_do[ma].giai_doan == "den_lay" and self._trong_khu_ke(xe.vi_tri_met):
                theo_diem.setdefault(xe.don_hang_hien_tai.ma_diem_lay, []).append(xe)
        for diem, cac_xe in theo_diem.items():
            if len(cac_xe) < 2 or diem in self._giu_diem_lay or diem in self._uu_tien_trong_ke:
                continue
            hang = self._hang_cho_lay[diem]
            if hang and hang[0] not in {xe.ma_xe for xe in cac_xe}:
                continue
            def thu_tu(xe):
                moc = [xe.vi_tri_met, *xe.tuyen_duong_met[xe.chi_so_diem_bam:]]
                dai = sum(dist(a, b) for a, b in zip(moc, moc[1:]))
                return dai, xe.ma_xe not in list(hang)[:1], xe.ma_xe
            sap_xep = sorted(cac_xe, key=thu_tu)
            dau = sap_xep[0].ma_xe
            self._uu_tien_trong_ke[diem] = dau
            if dau in hang:
                hang.remove(dau)
            hang.appendleft(dau)
            for xe in sap_xep[1:]:
                if xe.ma_xe not in hang:
                    hang.append(xe.ma_xe)

    def _diem_phuc_vu_dang_den(self, xe):
        giai_doan = self._tien_do[xe.ma_xe].giai_doan
        if giai_doan == "den_lay":
            ma = xe.don_hang_hien_tai.ma_diem_lay
            return ma, self._vung_lay[ma], self._giu_diem_lay, self._hang_cho_lay[ma]
        if giai_doan == "vao_tram":
            ma = xe.don_hang_hien_tai.ma_tram_giao
            return ma, self._vung_giao[ma], self._giu_tram, self._hang_cho_tram[ma]
        return None

    def _trong_khu_ke(self, vi_tri):
        return _khoang_cach_binh_phuong(vi_tri, self._hop_khu_ke) == 0

    def dang_cho_lay_ngoai_khu_ke(self, xe):
        return (self._tien_do[xe.ma_xe].giai_doan == "den_cho_lay"
                and self._tien_do[xe.ma_xe].o_cho_lay not in self._cac_o_khu_ke
                and not self._trong_khu_ke(xe.vi_tri_met))

    def dieu_phoi_lenh_vao_diem_phuc_vu(self, lenh, buoc_giay):
        """Nhận các xe sắp qua mép vùng trong cùng nhịp và chặn lượt vào trùng."""
        cac_yeu_cau = []
        for ma, (v, w) in lenh.items():
            if not v:
                continue
            xe = self.cac_xe[ma]
            diem = self._diem_phuc_vu_dang_den(xe)
            if diem is None:
                continue
            ma_diem, hop, dang_giu, hang = diem
            if dang_giu.get(ma_diem) == ma:
                continue
            qua_mep_khu_ke = (self._tien_do[ma].giai_doan == "den_lay"
                              and not self._trong_khu_ke(xe.vi_tri_met))
            hop_vao = self._hop_khu_ke if qua_mep_khu_ke else hop
            for luc in (buoc_giay / 2, buoc_giay):
                vi_tri = xe.du_doan_chuyen_dong(v, w, luc)[0]
                if _khoang_cach_binh_phuong(vi_tri, hop_vao) == 0:
                    cac_yeu_cau.append((luc, ma, diem, qua_mep_khu_ke))
                    break

        cac_diem_da_cho_vao_ke = set()
        for _, ma, (ma_diem, _, dang_giu, hang), qua_mep_khu_ke in sorted(cac_yeu_cau):
            if qua_mep_khu_ke:
                # Chỉ ghi lượt lấy khi cập nhật vị trí xác nhận xe đã qua mép.
                if ma_diem in dang_giu or (hang and hang[0] != ma) or ma_diem in cac_diem_da_cho_vao_ke:
                    lenh[ma] = 0.0, lenh[ma][1]
                else:
                    cac_diem_da_cho_vao_ke.add(ma_diem)
                continue
            if ma not in hang:
                hang.append(ma)
            if ma_diem in dang_giu or hang[0] != ma:
                lenh[ma] = 0.0, lenh[ma][1]

    def nhan_vi_tri(self, xe):
        ma = xe.ma_xe
        if self.quan_ly_nut.cap_nhat_vi_tri(ma, xe.vi_tri_met):
            self._tien_do[ma].cac_luot_qua.popleft()
        diem = self._diem_phuc_vu_dang_den(xe)
        if diem is None:
            return
        ma_diem, hop, dang_giu, hang = diem
        dang_di_lay = self._tien_do[ma].giai_doan == "den_lay"
        if dang_di_lay and self._trong_khu_ke(xe.vi_tri_met) and not hang and ma_diem not in dang_giu:
            hang.append(ma)
        if ma_diem not in dang_giu and _khoang_cach_binh_phuong(xe.vi_tri_met, hop) == 0:
            dang_giu[ma_diem] = ma
            if ma in hang:
                hang.remove(ma)
            if self._tien_do[ma].giai_doan == "den_lay":
                self._tien_do[ma].diem_lay_giu = ma_diem

    def ket_thuc_nhip(self):
        self.quan_ly_nut.ket_thuc_nhip_hoc()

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

    def _cap_nhat_phan_nhiem(self):
        cac_moc = []
        for ma, xe in self.cac_xe.items():
            td = self._tien_do[ma]
            o = td.o_hien_tai
            giay_con = 0.0
            don = xe.don_hang_hien_tai
            if don is not None:
                diem_lay = self._diem_lay[don.ma_diem_lay]
                if td.giai_doan in ("vao_tram", "roi_tram"):
                    o = td.o_dich
                    cac_dich = ()
                elif td.giai_doan == "giao":
                    cac_dich = ()
                else:
                    con_phai_lay = td.giai_doan in ("den_cho_lay", "cho_diem_lay", "den_lay", "lay")
                    dau = diem_lay if con_phai_lay else (td.o_dich or td.o_hien_tai)
                    tuyen = self.lap_tuyen.tuyen_den_tram(dau, don.ma_tram_giao)
                    if tuyen:
                        o = tuyen["cac_o"][-1]
                        cac_dich = (diem_lay, o) if con_phai_lay else (o,)
                    else:
                        cac_moc.append({"ma_xe": ma, "o_bat_dau": o, "luc_ranh_giay": self.luc_giay + 1e6})
                        continue
                giay_con = self._uoc_tinh_giay_con(xe, td, cac_dich)
                if td.giai_doan in ("den_cho_lay", "cho_diem_lay", "den_lay", "lay"):
                    giay_con += self.GIAY_LAY if td.giai_doan != "lay" else max(0, td.luc_xong - self.luc_giay)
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
        dau = td.o_hien_tai if o_bat_dau is None else o_bat_dau
        for dich in cac_dich:
            if giai_doan == "vao_tram":
                ma_tram = xe.don_hang_hien_tai.ma_tram_giao
                cam = set(o_cam_them)
                canh = self.ban_do.canh_o_met
                cam.update(tuple(floor(v / canh) for v in khac.vi_tri_met)
                           for khac in self.cac_xe.values() if khac is not xe)
                chang = self.lap_tuyen.tuyen_den_tram(dau, ma_tram, cam)
                if chang is None:
                    td.giai_doan = "chon_o_giao"
                    td.o_dich = None
                    td.luc_xong = self.luc_giay + 0.5
                    xe.dat_tuyen_duong(())
                    return
                o_dich = chang["cac_o"][-1]
            else:
                chang = self.lap_tuyen.tim_duong(dau, dich, o_cam_them=o_cam_them)
            if chang is None:
                raise RuntimeError(f"{ma}: {dau} -> {dich}")
            bat_dau = 1 if tuyen["cac_o"] else 0
            for khoa in tuyen:
                tuyen[khoa].extend(chang[khoa][bat_dau:])
            dau = tuple(dich)
        self.quan_ly_nut.huy_yeu_cau(ma)
        td.cac_luot_qua = deque(self.quan_ly_nut.cac_luot_qua(tuyen))
        td.o_dich = tuple(o_dich)
        td.o_trung_gian = tuple(o_trung_gian) if o_trung_gian is not None else None
        td.luc_bi_chan = None
        td.luc_thu_lai = 0.0
        td.diem_bat_dau_lui = None
        td.diem_chan = ()
        td.cho_loi_thong = False
        td.giai_doan = giai_doan
        td.theo_doi_chan_tuyen.clear()
        xe.dat_tuyen_duong(tuyen["cac_diem_met"])
        if o_bat_dau is not None:
            self._bam_doan_dau(xe)

    def _bam_doan_dau(self, xe):
        if len(xe.tuyen_duong_met) >= 2 and self._gioi_han_bam(xe) >= 1:
            # Xe đã nằm trên đoạn đầu thì bám mốc phía trước.
            dau, tiep = xe.tuyen_duong_met[:2]
            dai = dist(dau, tiep)
            doc, ngang = _chieu_len_doan(
                xe.vi_tri_met, dau, tiep[0] - dau[0], tiep[1] - dau[1], dai,
            )
            if 0 <= doc < dai and ngang <= 0.12:
                xe.chi_so_diem_bam = 1
            elif 0 < doc < dai and ngang <= self.ban_do.canh_o_met / 2:
                # Xe l?ch t?m sau khi n?: ki?m tra ?o?n nh?p l?i tr??c khi b? m?c.
                tia = self.mo_phong.cac_tia_theo_xe.get(xe.ma_xe, ())
                diem_can, _, _ = xe.dieu_khien._du_lieu_lidar(xe, tia)
                if xe.dieu_khien._doan_duong_trong(
                    xe.vi_tri_met, tiep, diem_can, xe.ban_kinh_met + xe.khoang_ho_an_toan_met,
                    self.mo_phong._tao_gioi_han(xe),
                ):
                    xe.chi_so_diem_bam = 1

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
        """Chọn ô chờ lấy hàng ở ngoài khu kệ."""
        dau = self._tien_do[xe.ma_xe].o_hien_tai if dau is None else dau
        cac_cho_khac = [td.o_cho_lay for td in self._tien_do.values()
                        if td.o_cho_lay is not None]
        tam_lay = self.ban_do.tam_o_sang_met(self._diem_lay[diem])
        hop = self._hop_diem_lay(diem)
        r = xe.ban_kinh_met + xe.khoang_ho_an_toan_met
        cam = self._o_cam_den_cho_lay(xe, diem)
        vat_can = self.ban_do.cac_hop_vat_can_met + self.cac_hop_them_met
        tam_khac = [self.ban_do.tam_o_sang_met(o) for o in cac_cho_khac]
        duong = self.lap_tuyen.tim_duong(dau, self._diem_lay[diem])
        if duong is None:
            return None
        # Ưu tiên ô trên tuyến đến, sau đó xét ô lân cận có đường đi tới kệ.
        nhan_trong_ke = diem in self._uu_tien_trong_ke and self._trong_khu_ke(xe.vi_tri_met)
        o_tranh = set()
        if nhan_trong_ke:
            chu = self.cac_xe[self._uu_tien_trong_ke[diem]]
            canh = self.ban_do.canh_o_met
            o_tranh.update(tuple(floor(v / canh) for v in p)
                           for p in [chu.vi_tri_met, *chu.tuyen_duong_met[chu.chi_so_diem_bam:]])
            for x, y in self._cac_o_khu_ke:
                if self.ban_do.nut_tai_o((x, y)):
                    o_tranh.update(((x,y), (x-1,y), (x+1,y), (x,y-1), (x,y+1)))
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
                        or o in o_tranh or (not nhan_trong_ke and self.ban_do.quy_tac_tai_o(o) == "bam_phai")
                        or o in self._o_loi_ra_lay[diem]):
                    continue
                if (_khoang_cach_binh_phuong(tam, hop) < (r + 0.1) ** 2
                        or any(dist(tam, t) < 1.0 for t in tam_khac)
                        or any(_khoang_cach_binh_phuong(tam, h) < r ** 2 for h in vat_can)
                        or any(_khoang_cach_binh_phuong(tam, xd.hop()) <= r ** 2
                               for xd in self.cac_xe_day)):
                    continue
                if nhan_trong_ke:
                    if any(dist(tam, khac.vi_tri_met) < 2*r for khac in self.cac_xe.values() if khac is not xe):
                        continue
                    if any(o in cho for cho in self._giu_o_cho_tram.values()):
                        continue
                    ve = self.lap_tuyen.tim_duong(o, self._diem_lay[diem])
                    if ve:
                        ung_vien.append((False, ve["quang_duong_met"], dist(tam, xe.vi_tri_met), o))
                else:
                    ung_vien.append((o not in tren_tuyen, dai, dist(tam, xe.vi_tri_met), o))
        for _, _, _, o in sorted(ung_vien):
            if (self.lap_tuyen.tim_duong(dau, o, o_cam_them=cam)
                    and self.lap_tuyen.tim_duong(o, self._diem_lay[diem])):
                return o
        return None

    def _o_cam_den_cho_lay(self, xe, diem):
        x, y = self._diem_lay[diem]
        cam = {(i, j) for i in (floor(x), ceil(x)) for j in (floor(y), ceil(y))}
        cam.update(td.o_cho_lay for ma, td in self._tien_do.items()
                   if ma != xe.ma_xe and td.o_cho_lay is not None)
        if not self._trong_khu_ke(xe.vi_tri_met) and self._tien_do[xe.ma_xe].o_cho_lay not in self._cac_o_khu_ke:
            cam.update(self._cac_o_khu_ke)
        return cam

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
        hop = self._vung_giao[ma_tram]
        da_giu = {o for cac_o in self._giu_o_cho_tram.values() for o in cac_o}
        da_giu.update(td.o_cho_lay for td in self._tien_do.values())
        ung_vien = []
        for cot in range(self.ban_do.so_cot):
            for hang in range(self.ban_do.so_hang):
                o = cot, hang
                if o in da_giu or o in self._cac_o_khu_ke or not self.ban_do.o_duoc_dat_vat_can(o):
                    continue
                tam = self.ban_do.tam_o_sang_met(o)
                cach_tram = _khoang_cach_binh_phuong(tam, hop)
                if cach_tram > (5 * canh) ** 2:
                    continue
                if any(_khoang_cach_binh_phuong(tam, h) < (xe.ban_kinh_met + xe.khoang_ho_an_toan_met) ** 2
                       for h in self.cac_hop_them_met):
                    continue
                if any(dist(tam, khac.vi_tri_met) < 0.60 for khac in self.cac_xe.values() if khac is not xe):
                    continue
                ung_vien.append((dist(xe.vi_tri_met, tam), cach_tram, o))
        for _, _, o in sorted(ung_vien):
            if self.lap_tuyen.tim_duong(dau, o) and self.lap_tuyen.tim_duong(o, self._tram_giao[ma_tram]["o_goc_giao"]):
                return o
        return None

    def _cap_quyen_lay_hang(self, xe):
        ma = xe.ma_xe
        diem = xe.don_hang_hien_tai.ma_diem_lay
        hang = self._hang_cho_lay[diem]
        if diem not in self._giu_diem_lay and hang and hang[0] == ma:
            td = self._tien_do[ma]
            dau = None
            if td.giai_doan == "den_cho_lay":
                dau = tuple(floor(v / self.ban_do.canh_o_met) for v in xe.vi_tri_met)
                if (self.ban_do.nut_tai_o(dau)
                        or any(self.quan_ly_nut.co_quyen(ma, luot.ma_nut) for luot in td.cac_luot_qua)):
                    return False
            self._dat_tuyen(xe, self._diem_lay[diem], "den_lay", o_bat_dau=dau)
            return True
        return False

    def _cap_quyen_vao_tram(self, xe):
        ma = xe.ma_xe
        ma_tram = xe.don_hang_hien_tai.ma_tram_giao
        hang = self._hang_cho_tram[ma_tram]
        td = self._tien_do[ma]
        if ma_tram in self._giu_tram or not hang or hang[0] != ma:
            return False
        if any(self.quan_ly_nut.co_quyen(ma, luot.ma_nut) for luot in td.cac_luot_qua):
            return False
        dau = tuple(floor(v / self.ban_do.canh_o_met) for v in xe.vi_tri_met)
        self._dat_tuyen(xe, self._tram_giao[ma_tram]["o_goc_giao"], "vao_tram", o_bat_dau=dau)
        if td.o_cho_tram is not None and not td.da_vao_o_cho_tram:
            if dau == td.o_cho_tram:
                td.da_vao_o_cho_tram = True
            else:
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

    def _nhan_don_ke_tiep(self, xe):
        ma = xe.ma_xe
        lich = self.lich_theo_xe[ma]
        if not lich:
            return False
        don = self.cac_don[lich[0]]
        xe.nhan_don(don)
        don.bat_dau(ma, self.luc_giay)
        lich.popleft()
        self._dat_tuyen(xe, self._diem_lay[don.ma_diem_lay], "den_lay")
        return True

    def _bat_dau_ve_bai(self, xe):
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
        hop_tram = self._vung_giao[ma_tram]
        khoang_an_toan = xe.ban_kinh_met + xe.khoang_ho_an_toan_met
        if _khoang_cach_binh_phuong(xe.vi_tri_met, hop_tram) >= khoang_an_toan ** 2:
            self._giu_tram.pop(ma_tram)
            td.tram_dang_roi = None

    def _re_vao_khu_cho_neu_ban(self, xe):
        diem = self._diem_phuc_vu_dang_den(xe)
        if diem is None:
            return False
        ma_diem, hop, dang_giu, hang = diem
        ma = xe.ma_xe
        chu = dang_giu.get(ma_diem)
        if chu == ma or (chu is None and (not hang or hang[0] == ma)):
            return False
        td = self._tien_do[ma]
        if td.giai_doan == "den_lay" and not self._trong_khu_ke(xe.vi_tri_met):
            hop = self._hop_khu_ke
        o = tuple(floor(v / self.ban_do.canh_o_met) for v in xe.vi_tri_met)
        tai_cua_giao = td.giai_doan == "vao_tram" and o in self.lap_tuyen.cac_o_cho_tram(ma_diem)
        nhuong_trong_ke = td.giai_doan == "den_lay" and ma_diem in self._uu_tien_trong_ke and self._trong_khu_ke(xe.vi_tri_met)
        if not nhuong_trong_ke and not tai_cua_giao and _khoang_cach_binh_phuong(xe.vi_tri_met, hop) > self.ban_do.canh_o_met ** 2:
            return False
        if any(self.quan_ly_nut.co_quyen(ma, luot.ma_nut) for luot in td.cac_luot_qua):
            return False

        if ma not in hang:
            hang.append(ma)
        if td.giai_doan == "vao_tram":
            self._di_den_o_cho_tram(xe)
            return td.giai_doan == "den_o_cho_tram"

        canh = self.ban_do.canh_o_met
        dau = tuple(floor(v / canh) for v in xe.vi_tri_met)
        o_cho = self._chon_o_cho_lay(xe, ma_diem, dau)
        if o_cho is None:
            return False
        td.o_cho_lay = o_cho
        cam = self._o_cam_den_cho_lay(xe, ma_diem)
        self._dat_tuyen(xe, o_cho, "den_cho_lay", o_cam_them=cam, o_bat_dau=dau)
        return True

    def _cap_nhat_cong_viec(self, xe):
        ma = xe.ma_xe
        td = self._tien_do[ma]
        giai_doan = td.giai_doan
        don = xe.don_hang_hien_tai
        self._giai_phong_tram_da_roi(xe, td)

        if td.diem_lay_giu is not None:
            tam_lay = self.ban_do.tam_o_sang_met(self._diem_lay[td.diem_lay_giu])
            if dist(xe.vi_tri_met, tam_lay) >= 0.65 and giai_doan not in ("den_lay", "lay"):
                self._uu_tien_trong_ke.pop(td.diem_lay_giu, None)
                self._giu_diem_lay.pop(td.diem_lay_giu)
                td.diem_lay_giu = None

        self._giai_phong_o_cho_tram(xe, td)
        if td.o_cho_lay is not None and giai_doan not in ("den_cho_lay", "cho_diem_lay"):
            if dist(xe.vi_tri_met, self.ban_do.tam_o_sang_met(td.o_cho_lay)) >= 0.65:
                td.o_cho_lay = None
        if giai_doan == "cho_diem_lay":
            self._cap_quyen_lay_hang(xe)
            return
        if giai_doan == "den_cho_lay" and self._cap_quyen_lay_hang(xe):
            return
        if giai_doan == "cho":
            if not self._nhan_don_ke_tiep(xe):
                self._bat_dau_ve_bai(xe)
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
            tram = self._tram_giao[don.ma_tram_giao]
            self._dat_tuyen(xe, tram["o_goc_giao"], "vao_tram")
            return

        if giai_doan == "chon_o_giao":
            if self.luc_giay >= td.luc_xong:
                self._dat_tuyen(xe, self._tram_giao[don.ma_tram_giao]["o_goc_giao"], "vao_tram")
            return

        if giai_doan == "den_o_cho_tram" and self._cap_quyen_vao_tram(xe):
            return
        if giai_doan == "cho_tram":
            self._cap_quyen_vao_tram(xe)
            return

        if self._re_vao_khu_cho_neu_ban(xe):
            return
        if self._diem_bam_tiep_theo(xe) is not None or td.cac_luot_qua:
            return
        td.o_hien_tai, td.o_dich = td.o_dich, None
        if giai_doan == "den_o_cho_tram":
            td.giai_doan = "cho_tram"
            td.da_vao_o_cho_tram = True
            self._cap_quyen_vao_tram(xe)
        elif giai_doan == "den_cho_lay":
            td.giai_doan = "cho_diem_lay"
            self._cap_quyen_lay_hang(xe)
        elif giai_doan == "den_lay":
            td.giai_doan = "lay"
            td.luc_xong = self.luc_giay + self.GIAY_LAY
        elif giai_doan == "vao_tram":
            td.giai_doan = "giao"
            td.luc_xong = self.luc_giay + self.GIAY_GIAO
        elif giai_doan == "roi_tram":
            td.giai_doan = "cho"
        elif giai_doan == "ve_bai":
            td.giai_doan = "canh_huong_do"

    def tim_lai_tuyen(self, xe, dau, o_can):
        td = self._tien_do[xe.ma_xe]
        if td.giai_doan == "den_cho_lay":
            diem = xe.don_hang_hien_tai.ma_diem_lay
            o_can = set(o_can) | self._o_cam_den_cho_lay(xe, diem)
        diem_cu = xe.tuyen_duong_met[xe.chi_so_diem_bam:]
        trung_gian = td.o_trung_gian
        if trung_gian is not None and self.ban_do.tam_o_sang_met(trung_gian) not in diem_cu:
            trung_gian = None
        dich = trung_gian if trung_gian is not None else td.o_dich
        if td.giai_doan == "vao_tram" and trung_gian is None:
            tuyen = self.lap_tuyen.tuyen_den_tram(dau, xe.don_hang_hien_tai.ma_tram_giao, o_can)
        else:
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
        td.o_dich = tuyen["cac_o"][-1]
        self.quan_ly_nut.huy_yeu_cau(xe.ma_xe)
        td.cac_luot_qua = deque(self.quan_ly_nut.cac_luot_qua(tuyen))
        td.theo_doi_chan_tuyen.clear()
        xe.dat_tuyen_duong(tuyen["cac_diem_met"])
        if dau == tuple(floor(v / self.ban_do.canh_o_met) for v in xe.vi_tri_met):
            self._bam_doan_dau(xe)
        td.luc_bi_chan = None
        td.diem_bat_dau_lui = None
        td.diem_chan = ()
        td.cho_loi_thong = False
        xe.dieu_khien._cac_diem_ne.pop(xe.ma_xe, None)
        return True

    def _loi_ra_con_trong(self, ma, luot):
        diem_ra = luot.cac_diem_met[-1]
        return (all(xe.ma_xe == ma or dist(xe.vi_tri_met, diem_ra) >= 0.60 for xe in self.cac_xe.values())
                and all(_khoang_cach_binh_phuong(diem_ra, hop) >= 0.35 ** 2
                        for hop in self.cac_hop_them_met + [xe_day.hop() for xe_day in self.cac_xe_day]))

    def _diem_bam_tiep_theo(self, xe):
        if xe.chi_so_diem_bam == 0:
            self._bam_doan_dau(xe)
        cac_diem = xe.tuyen_duong_met
        while xe.chi_so_diem_bam < len(cac_diem):
            i = xe.chi_so_diem_bam
            diem = cac_diem[i]
            da_toi = dist(xe.vi_tri_met, diem) <= 0.10
            if (not da_toi and i == 0 and not self._trong_khu_ke(xe.vi_tri_met)
                    and self._trong_khu_ke(diem) and self._gioi_han_bam(xe) > 0):
                sau = cac_diem[1]
                if not self._trong_khu_ke(sau):
                    dai = dist(diem, sau)
                    doc, ngang = _chieu_len_doan(xe.vi_tri_met, diem, sau[0] - diem[0], sau[1] - diem[1], dai)
                    # Xe đã ra khỏi khu kệ theo đoạn này, không kéo lại mốc phía sau.
                    da_toi = 0 < doc <= dai + 0.10 and ngang <= self.ban_do.canh_o_met / 2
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
                if not da_toi and doc_vao >= 0 and i < self._gioi_han_bam(xe):
                    moc_ra = self._moc_sau_goc_da_vao(xe, i)
                    if moc_ra is not None:
                        xe.chi_so_diem_bam = moc_ra
                        continue
            if not da_toi:
                return diem
            xe.chi_so_diem_bam += 1
        return None

    def _moc_sau_goc_da_vao(self, xe, i):
        cac_diem = xe.tuyen_duong_met
        _, doan_bam, goc_sap_toi = self._diem_dieu_khien(xe, cac_diem[i])
        if goc_sap_toi is None or abs(goc_sap_toi[0] - pi / 2) >= 0.01:
            return None
        _, goc, moc_ra = doan_bam
        dx, dy = moc_ra[0] - goc[0], moc_ra[1] - goc[1]
        dai = dist(goc, moc_ra)
        doc, ngang = _chieu_len_doan(xe.vi_tri_met, goc, dx, dy, dai)
        o_goc = tuple(round(v / self.ban_do.canh_o_met - 0.5) for v in goc)
        nguong_lech = 0.12 if self.ban_do.quy_tac_tai_o(o_goc) == "bam_phai" else 0.18
        # Dùng đúng góc mà điểm nhìn trước được phép bám.
        if nguong_lech <= doc <= dai + 0.10 and ngang <= nguong_lech:
            return cac_diem.index(goc, i) + 1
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

    def _goc_con_lai_khi_do(self, xe):
        goc = self.HUONG_DO_RAD - xe.huong_rad
        return atan2(sin(goc), cos(goc))


# Cap quyen qua nut giao va ghi nhan thoi gian cho.

@dataclass(frozen=True)
class LuotQuaNut:
    ma_nut: str
    chi_so_vao: int
    chi_so_ra: int
    o_ra: tuple
    cac_diem_met: tuple
    huong_vao: tuple
    huong_ra: tuple

    @property
    def diem_cho_met(self):
        return self.cac_diem_met[0]


@dataclass
class _LuotHoc:
    trang_thai: tuple
    hanh_dong: int
    giay_cho: float = 0.0


@dataclass
class _YeuCau:
    luot: LuotQuaNut
    luc_xin: float
    giay_qua_nut_uoc_tinh: float
    vi_tri_met: tuple
    da_vao: bool = False


def _chieu_len_huong(diem, moc, huong):
    return (diem[0] - moc[0]) * huong[0] + (diem[1] - moc[1]) * huong[1]


def _khoang_cach_hai_doan(a, b, c, d):
    # Mỗi đoạn A* song song với một trục, nên chỉ cần đo khe hở theo hai trục.
    dx = max(min(a[0], b[0]) - max(c[0], d[0]), min(c[0], d[0]) - max(a[0], b[0]), 0)
    dy = max(min(a[1], b[1]) - max(c[1], d[1]), min(c[1], d[1]) - max(a[1], b[1]), 0)
    return hypot(dx, dy)


class QuanLyNutGiao:
    TAM_XIN_QUYEN_MET = 0.45

    def __init__(self, ban_do, bo_chon_q, duong_kinh_met=0.50, khoang_ho_an_toan_met=0.10):
        if (not isfinite(duong_kinh_met) or duong_kinh_met <= 0
                or not isfinite(khoang_ho_an_toan_met) or khoang_ho_an_toan_met < 0):
            raise ValueError("Kích thước xe và khoảng hở không hợp lệ.")
        self.ban_do = ban_do
        self.bo_chon_q = bo_chon_q
        self.ban_kinh_met = duong_kinh_met / 2
        self.khoang_cach_tim_xe_met = duong_kinh_met + khoang_ho_an_toan_met
        self._vung_nut = {}
        canh = ban_do.canh_o_met
        for nut in ban_do.giao_thong["nut_giao"]:
            x, y = nut["o_goc"]
            self._vung_nut[nut["ma"]] = (
                x * canh, y * canh, (x + nut["rong"]) * canh, (y + nut["cao"]) * canh,
            )
        self._dang_cho = {}
        self._dang_giu_quyen = {}
        self._luot_hoc = {}

    def cac_luot_qua(self, tuyen):
        """Tách các đoạn vào và ra từng nút từ kết quả của A*."""
        cac_o = tuyen["cac_o"]
        cac_diem = tuyen["cac_diem_met"]
        cac_ma_nut = [self.ban_do.nut_tai_o(o) for o in cac_o]
        cac_luot = []
        i = 0
        while i < len(cac_o):
            ma_nut = cac_ma_nut[i]
            if ma_nut is None:
                i += 1
                continue

            j = i + 1
            while j < len(cac_o) and cac_ma_nut[j] == ma_nut:
                j += 1
            if i == 0 or j == len(cac_o) or cac_ma_nut[i - 1] is not None or cac_ma_nut[j] is not None:
                raise ValueError(f"Tuyến qua {ma_nut} cần ô tiếp cận và ô ra ngoài nút.")

            huong_vao = tuple(sau - truoc for truoc, sau in zip(cac_o[i - 1], cac_o[i]))
            huong_ra = tuple(sau - truoc for truoc, sau in zip(cac_o[j - 1], cac_o[j]))
            cac_luot.append(LuotQuaNut(
                ma_nut, i, j, tuple(cac_o[j]), tuple(cac_diem[i - 1:j + 1]), huong_vao, huong_ra,
            ))
            i = j
        return tuple(cac_luot)

    def xin_quyen(self, ma_xe, luot, vi_tri_met, luc_giay, van_toc_uoc_tinh_m_s=0.85):
        """Ghi nhận một lần xin quyền khi xe đang áp sát cửa vào trên tuyến."""
        if ma_xe in self._dang_cho or ma_xe in self._dang_giu_quyen:
            return False
        if (not isfinite(luc_giay) or luc_giay < 0
                or not isfinite(van_toc_uoc_tinh_m_s) or van_toc_uoc_tinh_m_s <= 0):
            raise ValueError("Thời điểm xin quyền và tốc độ ước tính phải hợp lệ.")

        canh = self.ban_do.canh_o_met
        dx, dy = luot.huong_vao
        do_doc = _chieu_len_huong(vi_tri_met, luot.diem_cho_met, luot.huong_vao)
        do_ngang = _chieu_len_huong(vi_tri_met, luot.diem_cho_met, (-dy, dx))
        if not (-self.TAM_XIN_QUYEN_MET <= do_doc <= canh / 2 and abs(do_ngang) < canh / 2):
            return False
        if self._than_cham_nut(luot.ma_nut, vi_tri_met):
            raise ValueError(f"{ma_xe} đã chạm nút trước khi xin quyền.")

        cac_diem = luot.cac_diem_met
        quang_duong = sum(dist(a, b) for a, b in zip(cac_diem, cac_diem[1:]))
        self._dang_cho[ma_xe] = _YeuCau(luot, luc_giay, quang_duong / van_toc_uoc_tinh_m_s, tuple(vi_tri_met))
        return True

    def diem_cho(self, ma_xe):
        yeu_cau = self._dang_cho.get(ma_xe)
        return None if yeu_cau is None else yeu_cau.luot.diem_cho_met

    def co_quyen(self, ma_xe, ma_nut):
        yeu_cau = self._dang_giu_quyen.get(ma_xe)
        return yeu_cau is not None and yeu_cau.luot.ma_nut == ma_nut

    def huy_yeu_cau(self, ma_xe):
        """Bỏ yêu cầu đang chờ khi tuyến đổi, giữ quyền đã cấp cho xe."""
        return self._dang_cho.pop(ma_xe, None) is not None

    def cap_quyen(self, luc_giay, loi_ra_con_trong):
        """Xét từng nút và trả về mã các xe vừa được cấp quyền.

        loi_ra_con_trong(ma_xe, luot) do mô phỏng cung cấp để kiểm tra xe hoặc
        vật cản tại cửa ra. Gọi sau khi đã nhận yêu cầu của mọi xe trong nhịp.
        """
        vua_cap = []
        for ma_nut in self._vung_nut:
            theo_lan = {}
            for ma_xe, yeu_cau in self._dang_cho.items():
                if yeu_cau.luot.ma_nut == ma_nut and yeu_cau.luc_xin <= luc_giay:
                    theo_lan.setdefault(yeu_cau.luot.huong_vao, []).append(ma_xe)

            ung_vien = []
            for lan in theo_lan.values():
                ma_xe = max(lan, key=self._vi_tri_doc_lan)
                if self._du_dieu_kien(ma_xe, loi_ra_con_trong):
                    ung_vien.append(ma_xe)
            ung_vien.sort(key=lambda xe: (self._dang_cho[xe].luc_xin, xe))

            while ung_vien:
                cac_luot = [self._dang_cho[xe].luot for xe in ung_vien]
                xung_dot = tuple((i, j) for i, j in combinations(range(len(ung_vien)), 2)
                                 if self._xung_dot(cac_luot[i], cac_luot[j]))
                tranh_luot = {i for cap in xung_dot for i in cap}
                chi_so_chon = [i for i in range(len(ung_vien)) if i not in tranh_luot]
                if not chi_so_chon:
                    cac_yeu_cau = [self._dang_cho[xe] for xe in ung_vien]
                    trang_thai = self.bo_chon_q.ma_hoa(
                        [luc_giay - yc.luc_xin for yc in cac_yeu_cau],
                        [yc.giay_qua_nut_uoc_tinh for yc in cac_yeu_cau],
                        [len(theo_lan[yc.luot.huong_vao]) - 1 for yc in cac_yeu_cau],
                        xung_dot,
                    )
                    if self.bo_chon_q.dang_hoc:
                        self._chot_luot_hoc(ma_nut, trang_thai)
                    hanh_dong = self.bo_chon_q.chon(trang_thai)
                    if self.bo_chon_q.dang_hoc:
                        self._luot_hoc[ma_nut] = _LuotHoc(trang_thai, hanh_dong)
                    chi_so_chon = [hanh_dong]

                for i in chi_so_chon:
                    ma_xe = ung_vien[i]
                    self._dang_giu_quyen[ma_xe] = self._dang_cho.pop(ma_xe)
                    vua_cap.append(ma_xe)
                bi_loai = set(chi_so_chon)
                for i, j in xung_dot:
                    if i in chi_so_chon or j in chi_so_chon:
                        bi_loai.update((i, j))
                ung_vien = [xe for i, xe in enumerate(ung_vien) if i not in bi_loai]
        return tuple(vua_cap)

    def _chot_luot_hoc(self, ma_nut, trang_thai_sau=None):
        luot = self._luot_hoc.pop(ma_nut, None)
        if luot is not None:
            self.bo_chon_q.cap_nhat_q(luot.trang_thai, luot.hanh_dong, luot.giay_cho, trang_thai_sau)

    def cong_thoi_gian_cho(self, buoc_giay):
        # Gọi sau cấp quyền, trước khi xe di chuyển và nhả nút.
        for yc in self._dang_cho.values():
            luot = self._luot_hoc.get(yc.luot.ma_nut)
            if luot is not None:
                luot.giay_cho += buoc_giay

    def ket_thuc_nhip_hoc(self):
        if self._luot_hoc:
            nut_con_xe = {yc.luot.ma_nut for yc in self._dang_cho.values()}
            nut_con_xe.update(yc.luot.ma_nut for yc in self._dang_giu_quyen.values())
            for ma_nut in self._luot_hoc.keys() - nut_con_xe:
                self._chot_luot_hoc(ma_nut)
        self.bo_chon_q.luu_neu_can()

    def cap_nhat_vi_tri(self, ma_xe, vi_tri_met):
        """Trả True nếu đuôi xe đã qua cửa ra và quyền vừa được trả."""
        if ma_xe in self._dang_cho:
            yeu_cau = self._dang_cho[ma_xe]
            if self._than_cham_nut(yeu_cau.luot.ma_nut, vi_tri_met):
                raise ValueError(f"{ma_xe} chạm nút khi chưa có quyền.")
            yeu_cau.vi_tri_met = tuple(vi_tri_met)

        yeu_cau = self._dang_giu_quyen.get(ma_xe)
        if yeu_cau is None:
            return False

        luot = yeu_cau.luot
        if self._than_cham_nut(luot.ma_nut, vi_tri_met):
            yeu_cau.da_vao = True
            return False
        do_ra = _chieu_len_huong(vi_tri_met, luot.cac_diem_met[-1], luot.huong_ra)
        if yeu_cau.da_vao and do_ra + self.ban_do.canh_o_met / 2 > self.ban_kinh_met:
            del self._dang_giu_quyen[ma_xe]
            return True
        return False

    def _vi_tri_doc_lan(self, ma_xe):
        yeu_cau = self._dang_cho[ma_xe]
        return _chieu_len_huong(yeu_cau.vi_tri_met, yeu_cau.luot.diem_cho_met, yeu_cau.luot.huong_vao)

    def _du_dieu_kien(self, ma_xe, loi_ra_con_trong):
        luot = self._dang_cho[ma_xe].luot
        return (self.ban_do.o_di_duoc(luot.o_ra) and loi_ra_con_trong(ma_xe, luot)
                and all(not self._xung_dot(luot, yc.luot) for yc in self._dang_giu_quyen.values()
                        if yc.luot.ma_nut == luot.ma_nut))

    def _than_cham_nut(self, ma_nut, vi_tri_met):
        x, y = vi_tri_met
        trai, duoi, phai, tren = self._vung_nut[ma_nut]
        return hypot(max(trai - x, 0, x - phai), max(duoi - y, 0, y - tren)) <= self.ban_kinh_met

    def _xung_dot(self, a, b):
        if a.huong_vao == b.huong_vao or a.huong_ra == b.huong_ra:
            return True
        return any(_khoang_cach_hai_doan(p, q, r, s) <= self.khoang_cach_tim_xe_met + 1e-9
                   for p, q in zip(a.cac_diem_met, a.cac_diem_met[1:])
                   for r, s in zip(b.cac_diem_met, b.cac_diem_met[1:]))
