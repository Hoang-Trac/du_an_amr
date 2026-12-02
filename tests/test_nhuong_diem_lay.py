import unittest
from math import dist

from mo_phong.kenh_lien_lac import KenhLienLac
from mo_phong.mo_phong_kho import MoPhongKho
from thuat_toan.nhuong_diem_lay import NhuongDiemLay


class TestDiemLay(unittest.TestCase):
    def test_chi_mot_xe_vao_va_phai_cho_tin_da_ra(self):
        kenh = KenhLienLac()
        cac_bo = [NhuongDiemLay(ma) for ma in ("R1", "R4")]
        for bo in cac_bo:
            bo.bat_dau("K1-B", bo.ma_xe + "-1", (3, 8))
            bo.doi_trang_thai("XIN_VAO", 0)
            bo.san_sang = True
            kenh.dang_ky(bo.ma_xe, "K1-B")

        def nhip(t):
            for bo in cac_bo:
                tin = bo.tao_tin(t)
                if tin:
                    kenh.gui(tin)
            kenh.chuyen_tin()
            for bo in cac_bo:
                bo.nhan(kenh.nhan(bo.ma_xe))
                bo.cap_nhat_bieu_quyet(t)

        for i in range(11):
            nhip(i / 10)
        r1, r4 = cac_bo
        self.assertFalse(r1.duoc_vao(1))
        self.assertTrue(r4.duoc_vao(1))
        r4.doi_trang_thai("RA", 1)
        nhip(1.1)
        self.assertFalse(r1.duoc_vao(3))
        r4.doi_trang_thai("DA_RA", 3)
        nhip(3)
        self.assertTrue(r1.duoc_vao(3))

    def test_diem_cho_cua_tung_ke(self):
        mp = MoPhongKho.doc_du_lieu(so_xe_day=4)
        for diem, tam in mp._diem_lay.items():
            for xe in mp.cac_xe.values():
                with self.subTest(diem=diem, xe=xe.ma_xe):
                    o = mp._chon_o_cho_lay(xe, diem)
                    self.assertIsNotNone(o)
                    self.assertTrue(mp.ban_do.o_duoc_dat_vat_can(o))
                    self.assertNotIn(o, mp._o_loi_ra_lay[diem])
                    self.assertGreaterEqual(dist(mp.ban_do.tam_o_sang_met(tam),
                                                 mp.ban_do.tam_o_sang_met(o)), 1.5)
