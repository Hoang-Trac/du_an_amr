import pickle
from collections import deque
from random import Random
import unittest

from mo_phong.don_hang import DonHang
from mo_phong.lich_su import LichSuMoPhong
from mo_phong.mo_phong_kho import MoPhongKho, cac_don_mau


class TestLichSu(unittest.TestCase):
    def trang_thai(self, gia_tri):
        if isinstance(gia_tri, Random):
            return gia_tri.getstate()
        if isinstance(gia_tri, dict):
            return {k: self.trang_thai(v) for k, v in gia_tri.items() if k != 'bang_q'}
        if isinstance(gia_tri, (list, tuple, deque)):
            return tuple(self.trang_thai(v) for v in gia_tri)
        if hasattr(gia_tri, '__dict__'):
            return self.trang_thai(vars(gia_tri))
        return gia_tri

    def setUp(self):
        self.mp = MoPhongKho.doc_du_lieu(so_xe_day=4)
        for don in cac_don_mau():
            self.mp.them_don(don)
        self.lich = LichSuMoPhong(self.mp)
        self.addCleanup(self.lich.dong)

    def test_tua_va_phat_lai_dung_toan_bo_trang_thai(self):
        cac_moc = [pickle.dumps(self.mp)]
        for _ in range(12):
            self.mp = self.lich.tien(self.mp)
            cac_moc.append(pickle.dumps(self.mp))
        for i in (12, 3, 0, 8):
            self.mp = self.lich.tua(i / 10)
            self.assertEqual(self.trang_thai(self.mp), self.trang_thai(pickle.loads(cac_moc[i])))
        self.mp = self.lich.tien(self.mp)
        self.assertEqual(self.trang_thai(self.mp), self.trang_thai(pickle.loads(cac_moc[9])))
        self.assertEqual(self.lich.luc_cuoi, 1.2)

    def test_chay_tiep_tu_trang_thai_khoi_phuc(self):
        for _ in range(5):
            self.mp = self.lich.tien(self.mp)
        ban_goc = pickle.loads(pickle.dumps(self.mp))
        ban_goc.cap_nhat()
        self.mp = self.lich.tua(0.5)
        self.mp = self.lich.tien(self.mp)
        self.assertEqual(self.trang_thai(self.mp), self.trang_thai(ban_goc))

    def test_sua_tai_qua_khu_tao_nhanh_moi(self):
        for _ in range(6):
            self.mp = self.lich.tien(self.mp)
        self.mp = self.lich.tua(0.2)
        self.mp.them_don(DonHang('THEM', 'K1-B', 'D1', 0.2))
        self.mp.cac_hop_them_met.append((0, 0, 0.75, 0.75))
        self.lich.ghi(self.mp)
        self.assertEqual(self.lich.luc_cuoi, 0.2)
        self.assertNotIn('THEM', self.lich.tua(0.1).cac_don)
        self.mp = self.lich.tien(self.lich.tua(0.1))
        self.assertIn('THEM', self.mp.cac_don)
        self.assertEqual(self.mp.cac_hop_them_met, [(0, 0, 0.75, 0.75)])
