<div align="center">

# 🤖 Dựng con lắc ngược từ con số 0

### Khóa học nhập môn điều khiển robot *thiếu cơ cấu chấp hành*, qua đúng **một** bài toán: cart-pole

<img src="docs/swingup.gif" alt="Cart-pole tự đánh đu lên rồi giữ thăng bằng" width="640">

*Chỉ một lực đẩy ngang lên xe, nhưng phải đưa con lắc từ dưới lên và giữ nó đứng thẳng.<br>
Đến cuối khóa, bạn sẽ tự viết được bộ điều khiển làm đúng điều trên.*

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/tuongnguyenminh17/underactuated-Robotics-course/blob/main/lessons/00_cong_cu.ipynb)
[![tests](https://github.com/tuongnguyenminh17/underactuated-Robotics-course/actions/workflows/tests.yml/badge.svg)](https://github.com/tuongnguyenminh17/underactuated-Robotics-course/actions/workflows/tests.yml)
![Python](https://img.shields.io/badge/python-3.10%2B-blue)
![Tiếng Việt](https://img.shields.io/badge/ng%C3%B4n%20ng%E1%BB%AF-Ti%E1%BA%BFng%20Vi%E1%BB%87t-red)
[![License](https://img.shields.io/badge/license-BSD--3-green)](LICENSE)

</div>

---

## Vì sao lại là cart-pole?

Hầu hết robot thú vị đều **thiếu cơ cấu chấp hành** (underactuated): người đi bộ, drone, máy bay, robot giữ thăng bằng.
Chúng có nhiều bậc tự do hơn số động cơ, nên ta không "ra lệnh" trực tiếp cho mọi bộ phận được, mà phải **khéo léo tận dụng động lực học**.

Cart-pole là phiên bản nhỏ nhất của bài toán đó: **2 bậc tự do, chỉ 1 động cơ**. Nó đủ đơn giản để hiểu trọn vẹn, nhưng đủ khó để chứa gần như mọi ý tưởng cốt lõi: mô hình Lagrange, tuyến tính hóa, LQR, vùng hút, điều khiển năng lượng.

Khóa học dựng lại một phần khóa [**Underactuated Robotics**](https://underactuated.csail.mit.edu) của **Russ Tedrake (MIT 6.832)**, viết lại bằng tiếng Việt cho người mới bắt đầu.

## Khóa học này dành cho ai?

- ✅ Sinh viên cơ điện tử, điều khiển, tự động hóa **mới vào lab**
- ✅ Biết Python **ở mức cơ bản** là đủ: mọi dòng code đều có chú thích tiếng Việt
- ✅ Từng học cơ học và đại số tuyến tính (đạo hàm, ma trận, trị riêng)
- ❌ **Không** cần biết trước về lý thuyết điều khiển, **không** cần cài phần mềm mô phỏng nặng nề

## Bạn sẽ làm được gì?

| | Sau bài | Bạn làm được |
|:-:|:-:|---|
| 🧮 | **01** | Tự dẫn phương trình chuyển động bằng Lagrange và mô phỏng chính xác bằng RK4 |
| 📐 | **02** | Tuyến tính hóa quanh vị trí dựng, đọc trị riêng, kiểm tra tính điều khiển được |
| ⚖️ | **03** | Thiết kế LQR giữ thăng bằng, hiểu cái giá của việc chọn Q và R |
| 🗺️ | **04** | Vẽ "bản đồ" những trạng thái mà bộ điều khiển cứu được, bằng hàng nghìn mô phỏng chạy song song |
| 🎢 | **05** | Đánh đu con lắc lên bằng năng lượng và ghép với LQR, như trong ảnh động ở trên |
| 🧭 | **06** | Lập kế hoạch swing-up tôn trọng giới hạn lực, bám nó bằng TVLQR, và dùng MPC giữ xe trong ray |

## Bắt đầu trong 1 phút

**Cách nhanh nhất:** bấm nút **Open in Colab** ở trên, rồi nhấn `Shift + Enter` từng ô. Không cần cài gì.

**Chạy trên máy (VS Code):**

```bash
git clone https://github.com/tuongnguyenminh17/underactuated-Robotics-course.git
cd underactuated-Robotics-course
pip install -r requirements.txt      # chỉ cần numpy, scipy, matplotlib
```

Sau đó mở `lessons/00_cong_cu.ipynb` trong VS Code (cài extension **Jupyter**) và chạy ô đầu tiên. Xem hướng dẫn chi tiết [ở bên dưới](#cách-chạy-chi-tiết).

---

## Lộ trình

| # | Bài học | Nội dung chính | Sách Tedrake | Mở |
|---|---|---|---|---|
| 00 | [Công cụ](lessons/00_cong_cu.ipynb) | NumPy, Matplotlib, Euler vs RK4, gặp cart-pole | – | [![Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/tuongnguyenminh17/underactuated-Robotics-course/blob/main/lessons/00_cong_cu.ipynb) |
| 01 | [Mô hình hóa](lessons/01_mo_hinh_hoa.ipynb) | Underactuated là gì, Lagrange, dạng manipulator, năng lượng, khối tâm | Ch.1, Ch.3, Phụ lục B | [![Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/tuongnguyenminh17/underactuated-Robotics-course/blob/main/lessons/01_mo_hinh_hoa.ipynb) |
| 02 | [Tuyến tính hóa](lessons/02_tuyen_tinh_hoa.ipynb) | Điểm cân bằng, A và B, trị riêng, sai số tuyến tính hóa, controllability | Ch.3, Ch.8 | [![Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/tuongnguyenminh17/underactuated-Robotics-course/blob/main/lessons/02_tuyen_tinh_hoa.ipynb) |
| 03 | [LQR](lessons/03_lqr.ipynb) | Hàm chi phí, Riccati, so sánh Q/R, giới hạn lực | Ch.8 | [![Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/tuongnguyenminh17/underactuated-Robotics-course/blob/main/lessons/03_lqr.ipynb) |
| 04 | [Vùng hút](lessons/04_vung_hut.ipynb) | Quét lưới song song, đường mức eᵀSe, ngưỡng chuyển chế độ | Ch.9 | [![Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/tuongnguyenminh17/underactuated-Robotics-course/blob/main/lessons/04_vung_hut.ipynb) |
| 05 | [Swing-up](lessons/05_swing_up.ipynb) | Năng lượng, PFL, chứng minh dE/dt, bộ lai swing-up + LQR | Ch.2, Ch.3 | [![Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/tuongnguyenminh17/underactuated-Robotics-course/blob/main/lessons/05_swing_up.ipynb) |
| 06 | [Tối ưu quỹ đạo và MPC](lessons/06_toi_uu_quy_dao.ipynb) | Direct collocation (hình thang, Hermite-Simpson), điểm khởi đầu, TVLQR, MPC có ràng buộc ray | Ch.8, Ch.10 | [![Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/tuongnguyenminh17/underactuated-Robotics-course/blob/main/lessons/06_toi_uu_quy_dao.ipynb) |
| 07 | *Sắp có:* Bền vững và nhận dạng hệ thống | | Ch.13, Ch.18 | |
| 08 | *Sắp có:* Đồ án (nối sang điều khiển nơ-ron thích nghi) | | | |

### Bài tập có tự chấm

Mỗi bài tập có ô `# TODO` để bạn điền code. Ô kiểm tra ngay bên dưới in ✅ nếu đúng, hoặc ❌ kèm gợi ý nếu sai.
Lời giải nằm trong [`solutions/`](solutions/). Hãy tự làm trước khi xem!

| Bài tập | Đi kèm bài | Bạn sẽ làm |
|---|---|---|
| [ex01](exercises/ex01_dong_luc_hoc.ipynb) | 01 | Tự viết f(s, u), năng lượng, ma trận khối lượng |
| [ex02](exercises/ex02_tuyen_tinh_hoa.ipynb) | 02 | A, B giải tích, Jacobian số, ma trận điều khiển được |
| [ex03](exercises/ex03_lqr.ipynb) | 03 | Tính K; chứng minh một giới hạn lực; chỉnh Q/R để \|u\| ≤ 26 N, \|x\| ≤ 0.6 m |
| [ex05](exercises/ex05_swing_up.ipynb) | 05 | Tự viết năng lượng, PFL, luật swing-up, ghép với LQR |
| [ex06](exercises/ex06_toi_uu_quy_dao.ipynb) | 06 | Tự viết defect, đo bậc chính xác, swing-up với 20 N, ma trận dự báo của MPC |

## Cách chạy chi tiết

### Google Colab

Bấm nút **Open in Colab** trong bảng trên, rồi chạy ô đầu tiên (ô cài đặt). Ô này tự `git clone` repo vào Colab để `import cartpole` dùng được.

### VS Code trên máy

```bash
git clone https://github.com/tuongnguyenminh17/underactuated-Robotics-course.git
cd underactuated-Robotics-course
python -m venv .venv
# Windows:  .venv\Scripts\activate      Linux/macOS:  source .venv/bin/activate
pip install -r requirements.txt
```

1. Mở thư mục repo trong VS Code, cài extension **Jupyter** và **Python**.
2. Mở một notebook trong `lessons/`, chọn kernel là `.venv` (góc trên bên phải).
3. Chạy ô cài đặt đầu tiên, rồi chạy lần lượt từng ô bằng `Shift + Enter`.

> Ô cài đặt thêm thư mục cha (`..`) vào `sys.path`, nên notebook phải được mở **từ đúng thư mục của nó** (VS Code làm điều này mặc định).

## Cấu trúc repo

```
cartpole/          thư viện dùng chung (đã kiểm tra bằng tests/)
  params.py        tham số: mc = 10 kg, mp = 1 kg, l = 0.5 m, g = 9.81
  dynamics.py      f(s, u), dạng manipulator, năng lượng
  simulate.py      Euler, RK4, simulate(), simulate_lqr_batch() (vector hóa)
  linearize.py     A, B giải tích và số, controllability
  controllers.py   LQR, EnergySwingUp, SwingUpAndBalance
  trajopt.py       direct collocation, TVLQRTracker, LinearMPC
  viz.py           vẽ hình, đồ thị, animation (to_jshtml)
  checks.py        hàm tự chấm cho bài tập
lessons/           bài học 00–06
exercises/         bài tập (có ô TODO)
solutions/         lời giải
tests/             pytest cho thư viện
docs/              hình minh họa cho README
```

**Quy ước:** trạng thái $s = [x, \theta, \dot x, \dot\theta]$, với $\theta = 0$ là **treo xuống** và $\theta = \pi$ là **dựng thẳng**. $u$ là lực ngang lên xe, đầu vào duy nhất.
Màu trong mọi hình: **xe** <code>#1D9E75</code> (xanh, có cơ cấu chấp hành), **con lắc** <code>#D85A30</code> (cam, không có).

## Kiểm tra (cho người phát triển)

```bash
pip install -r requirements-dev.txt
pytest tests                                   # thư viện
pytest --nbmake lessons solutions              # chạy toàn bộ notebook
```

GitHub Actions chạy cả hai lệnh trên mỗi lần push (`.github/workflows/tests.yml`).

## Nguồn và giấy phép

- Sách: Russ Tedrake, *Underactuated Robotics: Algorithms for Walking, Running, Swimming, Flying, and Manipulation*, Course Notes for MIT 6.832, <https://underactuated.csail.mit.edu>.
- Code gốc: <https://github.com/RussTedrake/underactuated> (BSD 3-Clause). Notebook gốc để đối chiếu: `book/acrobot/cartpole.ipynb`, `book/acrobot/exercises/cartpole_balancing.ipynb`, `book/acrobot/exercises/cartpoles_urdf.ipynb`.
- Repo này: BSD 3-Clause, xem [LICENSE](LICENSE) (gồm cả ghi chú bản quyền của khóa gốc).
