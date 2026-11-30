# CLAUDE.md: bối cảnh dự án khóa học cart-pole

Bắt đầu trên claude.ai, tiếp tục bằng Claude Code ngày 2026-11-26.
**Trả lời người dùng bằng tiếng Việt.**

## Người dùng và mục tiêu
- Tường, sinh viên năm 4 ngành Cơ điện tử, ĐH Bách khoa Hà Nội. Đang làm đề tài adaptive neural control (A-NC) cho cart-pole, abstract gửi hội nghị ICOMMA 2027.
- Tự nhận yếu về code, nên cần giải thích kỹ và chú thích tiếng Việt. Thích giải thích từng bước kèm ví dụ và hình. Không thích slide toàn chữ: cần hình minh họa, animation.
- Repo là khóa học nhỏ dạy nền tảng robotics cho thành viên mới của lab. Khóa dựng lại một phần *Underactuated Robotics* (Tedrake, MIT 6.832, BSD 3-Clause) và **chỉ dùng cart-pole**.
- Repo GitHub: `tuongnguyenminh17/underactuated-Robotics-course` (không phải `cartpole-course`). Ô cài đặt của notebook clone repo này vào `/content/underactuated-Robotics-course` khi chạy trên Colab.

## Quy ước kỹ thuật (đã chốt)
- Tham số theo `cartpole.urdf`: mc = 10, mp = 1 (khối lượng điểm), l = 0.5, g = 9.81.
- s = [x, theta, xdot, thetadot]; theta = 0 là treo xuống, theta = pi là dựng thẳng; u là lực ngang lên xe.
- Chỉ dùng NumPy, SciPy, Matplotlib. Animation dùng `to_jshtml()`. Màu: xe `#1D9E75`, con lắc `#D85A30`.
- Controller có dạng gọi được `u = ctrl(t, s)`.

## Cách sinh notebook
Notebook được dựng bằng script (nbformat) với marker `%%md` / `%%code`. Bài tập và lời giải được sinh từ **một nguồn**, đánh dấu `#<<SOL … #>>SOL` và `#<<TODO … #>>TODO`. Các script dựng không nằm trong repo. Muốn sửa nội dung thì sửa thẳng file .ipynb, và **sửa cả hai bản** exercises/ và solutions/.
Notebook được commit **không kèm output** (animation làm file nặng vài MB).

## Kết quả đã kiểm tra (tests/test_library.py, 27 test)
- f khớp dạng manipulator (sai số 7e-15). Với u = 0 trong 10 s: RK4 lệch năng lượng ~1e-6, Euler ~5 J.
- A, B giải tích khớp A, B số (3e-9). Trị riêng tại vị trí dựng 0, 0, ±4.646.
- LQR mặc định K ≈ [-10.0, 288.3, -19.2, 62.8]; từ pi − 0.3 hội tụ, |u| max ≈ 86 N.
- Swing-up + LQR từ theta = 0.1 (thời gian ổn định): None 7.0 s, 50 N 7.9 s, 30 N 8.5 s, 20 N 10.4 s, 10 N 17.3 s (chuyển chế độ 5 lần), 8 N 24 s; **≤ 6 N thì thất bại**. (Ghi chú cũ "thất bại với 10 N" là SAI: 10 N chỉ chậm hơn. Bài 05 so sánh 30 / 10 / 5 N.)
- Vùng hút LQR (lưới 81×81, theta trong pi ± 1.5, thetadot trong ±5, T = 6 s): 26 % hội tụ; với u_max = 30 là 25 %.
- Ngưỡng chuyển eᵀSe < S[1,1]·0.25² = 561. Mức an toàn thực nghiệm: ρ ≈ 1065 khi không giới hạn lực (ngưỡng an toàn), nhưng **ρ ≈ 307 khi u_max = 30**: chỉ 94 % điểm trong elip ngưỡng hội tụ. Bài 04 trình bày đúng điều này.
- Định lý dùng cho ex03: mọi K ổn định có K_x < 0 và K_theta > (mc+mp)g + |K_x|·l ≈ 108, nên từ pi − 0.4 thì |u(0)| > 43 N. Giữ con lắc nghiêng δ cần ≈ (mc+mp)·g·tan δ (46 N tại 0.4 rad). Đề ex03 "|u| < 30 N từ pi − 0.4" ban đầu là **bất khả thi**; đề đã sửa: từ pi − 0.1, |u| ≤ 26 N, |x| ≤ 0.6 m, hội tụ trong 15 s. Lời giải Q = diag(100, 1, 1, 0.1), R = 10 cho 25.4 N, 0.41 m.
- Swing-up không tự khởi động nếu bắt đầu đúng tại theta = 0, thetadot = 0 (dE/dt = 0).
- Bài 06 (`cartpole/trajopt.py`): direct collocation + SLSQP, Jacobian giải tích (khớp sai phân 2e-10). Hermite-Simpson mặc định; hình thang chỉ để dạy (bậc log-log của defect: 3 và ~4.7). Hình thang N = 40 quá thô: TVLQR bám kém.
- Không giới hạn lực, T = 3, N = 30: hội tụ, |u| max 123 N. Với |u| ≤ 30 N, T = 5, N = 40: điểm khởi đầu tuyến tính **thất bại**; `swing_guess` n = 2 hoặc 3 hội tụ, chi phí 1731; n = 1 hết vòng lặp, chi phí 3033.
- Vòng hở thất bại (kể cả mô hình đúng). TVLQR (Q = diag(10,100,1,10), R = 0.1, S(T) = S_LQR) ổn định sau 5.0 s, |x| ≤ 0.41 m, kể cả khi mp = 1.2. So với bộ lai bài 05 (30 N, từ theta = 0.1): 8.5 s, |x| 1.59 m.
- 20 N: T = 7, N = 56, n = 3 cho ổn định 7.0 s (bộ lai: 10.4 s). 10 N: không tìm được quỹ đạo (T 8–10).
- MPC tuyến tính (H = 40, dt 0.05, QP giải bằng ADMM tự viết, ~15 ms/lần): không ràng buộc ≈ LQR. MPC có giới hạn lực **không** tốt hơn LQR cắt lực (vùng hút còn nhỏ hơn), nên bài 06 dùng ràng buộc **ray**: từ pi − 0.2, LQR chạy 0.70 m, MPC |x| ≤ 0.5 giữ 0.50 m; ray 0.4 vượt ~1 cm; ray 0.3 thất bại.

## Trạng thái
Đã xong: thư viện `cartpole/`, bài học 00–06, bài tập + lời giải ex01, ex02, ex03, ex05, ex06, tests, CI (pytest + nbmake), README, LICENSE.

Đã push lên `main` (2026-11-26). Các file ban đầu (`chapter1/`, `chapter2/`, `9.2.pptx`) đã xóa khỏi repo; slide `9.2.pptx` ("Chap 9 Lyapunov Analysis") được giữ bản sao ở `d:/chapter9/9.2.pptx`.
README mở đầu bằng `docs/swingup.gif` (swing-up + LQR, u_max = 30 N), render bằng matplotlib PillowWriter.

Còn lại: `07` bền vững và nhận dạng hệ thống (Ch.13, Ch.18), `08` đồ án (nối sang A-NC).

## Ánh xạ sang sách Tedrake
Ch.1 (Fully vs underactuated), Ch.2 (Pendulum: energy shaping), Ch.3 (Acrobots/Cart-poles), Ch.8 (LQR), Ch.9 (Lyapunov), Ch.10 (Trajectory optimization), Ch.13 (Robust/adaptive), Ch.18 (System ID), Phụ lục B (Multibody).
Notebook gốc để đối chiếu: `book/acrobot/cartpole.ipynb`, `book/acrobot/exercises/cartpole_balancing.ipynb`, `book/acrobot/exercises/cartpoles_urdf.ipynb`.
