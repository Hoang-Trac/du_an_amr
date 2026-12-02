"""Lưu và phát lại trạng thái mô phỏng theo thời gian."""

from bisect import bisect_left
from io import BytesIO
import pickle
from tempfile import TemporaryFile
import zlib


class _LuuTrangThai(pickle.Pickler):
    def __init__(self, tep, bang_q):
        super().__init__(tep, protocol=pickle.HIGHEST_PROTOCOL)
        self.bang_q = bang_q

    def persistent_id(self, doi_tuong):
        # Bảng Q chỉ được tra cứu. Giữ một bản chung, vẫn lưu RNG riêng mỗi nhịp.
        return "bang_q" if doi_tuong is self.bang_q else None


class _DocTrangThai(pickle.Unpickler):
    def __init__(self, tep, bang_q):
        super().__init__(tep)
        self.bang_q = bang_q

    def persistent_load(self, ma):
        if ma != "bang_q":
            raise pickle.UnpicklingError("Tham chiếu trạng thái không hợp lệ.")
        return self.bang_q


class LichSuMoPhong:
    def __init__(self, mo_phong):
        self._tep = TemporaryFile()
        self._bang_q = mo_phong.quan_ly_nut.bo_chon_q.bang_q
        self._cac_luc = []
        self._cac_doan = []
        self.chi_so = -1
        self.ghi(mo_phong)

    @property
    def luc_cuoi(self):
        return self._cac_luc[-1]

    def ghi(self, mo_phong):
        bo_dem = BytesIO()
        _LuuTrangThai(bo_dem, self._bang_q).dump(mo_phong)
        du_lieu = zlib.compress(bo_dem.getvalue(), level=1)
        cat = self.chi_so + 1
        if self.chi_so >= 0 and self._cac_luc[self.chi_so] == mo_phong.luc_giay:
            cat = self.chi_so
        vi_tri = self._cac_doan[cat][0] if cat < len(self._cac_doan) else self._tep.seek(0, 2)
        self._tep.seek(vi_tri)
        self._tep.write(du_lieu)
        self._tep.truncate()
        del self._cac_luc[cat:]
        del self._cac_doan[cat:]
        self._cac_luc.append(mo_phong.luc_giay)
        self._cac_doan.append((vi_tri, len(du_lieu)))
        self.chi_so = cat

    def _doc(self, chi_so):
        vi_tri, do_dai = self._cac_doan[chi_so]
        self._tep.seek(vi_tri)
        du_lieu = zlib.decompress(self._tep.read(do_dai))
        mo_phong = _DocTrangThai(BytesIO(du_lieu), self._bang_q).load()
        self.chi_so = chi_so
        return mo_phong

    def tua(self, giay):
        chi_so = min(bisect_left(self._cac_luc, giay), len(self._cac_luc) - 1)
        if chi_so > 0 and abs(self._cac_luc[chi_so - 1] - giay) < abs(self._cac_luc[chi_so] - giay):
            chi_so -= 1
        return self._doc(chi_so)

    def tien(self, mo_phong):
        if self.chi_so + 1 < len(self._cac_luc):
            return self._doc(self.chi_so + 1)
        mo_phong.cap_nhat()
        self.ghi(mo_phong)
        return mo_phong

    def dong(self):
        self._tep.close()
