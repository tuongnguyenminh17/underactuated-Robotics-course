# Khóa học cart-pole: nền tảng điều khiển robot thiếu cơ cấu chấp hành

Khóa học nhỏ dành cho thành viên mới của lab. Khóa dựng lại một phần khóa
[*Underactuated Robotics*](https://underactuated.csail.mit.edu) của Russ Tedrake (MIT 6.832),
**chỉ dùng một mô hình: cart-pole** (xe đẩy con lắc ngược).

Mọi bài học là **Jupyter notebook**, viết bằng tiếng Việt, nhiều hình và animation, chạy được trên **Google Colab** lẫn **VS Code**.
Chỉ cần NumPy, SciPy, Matplotlib; không cần cài Drake.

<p align="center">
  <b>Xe</b> (màu xanh <code>#1D9E75</code>): có cơ cấu chấp hành &nbsp;·&nbsp;
  <b>Con lắc</b> (màu cam <code>#D85A30</code>): không có
</p>

## Lộ trình

| # | Bài học | Nội dung chính | Sách Tedrake | Colab |
|---|---|---|---|---|
| 00 | [Công cụ](lessons/00_cong_cu.ipynb) | NumPy, Matplotlib, Euler vs RK4, gặp cart-pole | – | [![Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/tuongnguyenminh17/underactuated-Robotics-course/blob/main/lessons/00_cong_cu.ipynb) |
| 01 | [Mô hình hóa](lessons/01_mo_hinh_hoa.ipynb) | Underactuated là gì, Lagrange, dạng manipulator, năng lượng, khối tâm | Ch.1, Ch.3, Phụ lục B | [![Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/tuongnguyenminh17/underactuated-Robotics-course/blob/main/lessons/01_mo_hinh_hoa.ipynb) |
| 02 | [Tuyến tính hóa](lessons/02_tuyen_tinh_hoa.ipynb) | Điểm cân bằng, A và B, trị riêng, sai số tuyến tính hóa, controllability | Ch.3, Ch.8 | [![Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/tuongnguyenminh17/underactuated-Robotics-course/blob/main/lessons/02_tuyen_tinh_hoa.ipynb) |
| 03 | [LQR](lessons/03_lqr.ipynb) | Hàm chi phí, Riccati, so sánh Q/R, giới hạn lực | Ch.8 | [![Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/tuongnguyenminh17/underactuated-Robotics-course/blob/main/lessons/03_lqr.ipynb) |
| 04 | [Vùng hút](lessons/04_vung_hut.ipynb) | Quét lưới song song, đường mức eᵀSe, ngưỡng chuyển chế độ | Ch.9 | [![Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/tuongnguyenminh17/underactuated-Robotics-course/blob/main/lessons/04_vung_hut.ipynb) |
| 05 | [Swing-up](lessons/05_swing_up.ipynb) | Năng lượng, PFL, chứng minh dE/dt, bộ lai swing-up + LQR | Ch.2, Ch.3 | [![Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/tuongnguyenminh17/underactuated-Robotics-course/blob/main/lessons/05_swing_up.ipynb) |
| 06 | *Sắp có:* Tối ưu quỹ đạo / MPC | | Ch.10 | |
| 07 | *Sắp có:* Bền vững và nhận dạng hệ thống | | Ch.13, Ch.18 | |
| 08 | *Sắp có:* Đồ án (nối sang điều khiển nơ-ron thích nghi) | | | |

### Bài tập

Mỗi bài tập có ô `# TODO` để bạn điền code, kèm ô **tự chấm** in ✅ hoặc ❌ và gợi ý.
Lời giải nằm trong [`solutions/`](solutions/). Hãy tự làm trước khi xem!

| Bài tập | Đi kèm bài | Bạn sẽ làm |
|---|---|---|
| [ex01](exercises/ex01_dong_luc_hoc.ipynb) | 01 | Tự viết f(s, u), năng lượng, ma trận khối lượng |
| [ex02](exercises/ex02_tuyen_tinh_hoa.ipynb) | 02 | A, B giải tích, Jacobian số, ma trận điều khiển được |
| [ex03](exercises/ex03_lqr.ipynb) | 03 | Tính K; chứng minh một giới hạn lực; chỉnh Q/R để \|u\| ≤ 26 N, \|x\| ≤ 0.6 m |
| [ex05](exercises/ex05_swing_up.ipynb) | 05 | Tự viết năng lượng, PFL, luật swing-up, ghép với LQR |

## Cách chạy

### Cách 1: Google Colab (không cần cài gì)

Bấm nút **Open in Colab** trong bảng trên, rồi chạy ô đầu tiên (ô cài đặt). Ô này tự `git clone` repo vào Colab để `import cartpole` dùng được.

### Cách 2: VS Code trên máy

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
  viz.py           vẽ hình, đồ thị, animation (to_jshtml)
  checks.py        hàm tự chấm cho bài tập
lessons/           bài học 00–05
exercises/         bài tập (có ô TODO)
solutions/         lời giải
tests/             pytest cho thư viện
```

**Quy ước:** trạng thái $s = [x, \theta, \dot x, \dot\theta]$, với $\theta = 0$ là **treo xuống** và $\theta = \pi$ là **dựng thẳng**. $u$ là lực ngang lên xe, đầu vào duy nhất.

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
