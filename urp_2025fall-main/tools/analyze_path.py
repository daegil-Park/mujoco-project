import argparse
import math
import numpy as np


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def parse_args():
    p = argparse.ArgumentParser(
        description="planned_path.txt (x y z roll pitch yaw) 평가: 경로 길이/회전/커버리지/점수"
    )
    p.add_argument(
        "--path",
        default="planned_path.txt",
        help="분석할 경로 파일 (x y z roll pitch yaw)"
    )
    p.add_argument("--x-min", type=float, required=True, help="평가 영역 xmin")
    p.add_argument("--x-max", type=float, required=True, help="평가 영역 xmax")
    p.add_argument("--y-min", type=float, required=True, help="평가 영역 ymin")
    p.add_argument("--y-max", type=float, required=True, help="평가 영역 ymax")
    p.add_argument("--pad-diameter", type=float, default=0.15, help="패드 지름 [m]")
    p.add_argument("--w-dist", type=float, default=1.0, help="거리 비용 가중치")
    p.add_argument("--w-rot", type=float, default=0.1, help="회전 비용 가중치")
    p.add_argument("--alpha", type=float, default=1.0, help="최종 점수에서 경로 비용 비중")
    p.add_argument("--beta", type=float, default=1.0, help="최종 점수에서 (1-커버리지) 비중")
    return p.parse_args()


def main():
    args = parse_args()

    data = np.loadtxt(args.path)
    if data.shape[1] < 6:
        raise RuntimeError("TXT 형식은 x y z roll pitch yaw 여섯 컬럼이어야 합니다.")

    pos = data[:, 0:3]
    rpy = data[:, 3:6]

    if pos.shape[0] < 2:
        raise RuntimeError("웨이포인트가 2개 이상이어야 경로를 계산할 수 있습니다.")

    # 1) 거리 합산
    seg_len = np.linalg.norm(pos[1:] - pos[:-1], axis=1)
    L_total = float(seg_len.sum())

    # 2) 회전 합산 (yaw wrap 포함)
    drpy = rpy[1:] - rpy[:-1]
    drpy[:, 2] = np.vectorize(wrap_angle)(drpy[:, 2])
    seg_rot = np.linalg.norm(drpy, axis=1)
    R_total = float(seg_rot.sum())

    # 3) 경로 비용
    J_path = args.w_dist * L_total + args.w_rot * R_total

    # 4) 커버리지 근사
    pad_radius = args.pad_diameter / 2.0
    h = pad_radius / 3.0
    gx = np.arange(args.x_min, args.x_max + h, h)
    gy = np.arange(args.y_min, args.y_max + h, h)
    GX, GY = np.meshgrid(gx, gy)
    grid = np.stack([GX.ravel(), GY.ravel()], axis=1)

    covered = np.zeros(len(grid), dtype=bool)
    for i, g in enumerate(grid):
        d = np.linalg.norm(pos[:, :2] - g, axis=1).min()
        covered[i] = (d <= pad_radius)

    C = covered.mean()
    A_total = (args.x_max - args.x_min) * (args.y_max - args.y_min)
    A_covered = covered.sum() * (h * h)
    A_uncovered = A_total - A_covered

    # 5) 최종 점수
    J_total = args.alpha * J_path + args.beta * (1.0 - C)

    print("==== Path Analysis ====")
    print(f"File                    : {args.path}")
    print(f"Number of waypoints     : {pos.shape[0]}")
    print(f"Total path length L     : {L_total:.4f} m")
    print(f"Total rotation  R       : {R_total:.4f} rad")
    print(f"Path cost   J_path      : {J_path:.4f} (w_dist={args.w_dist}, w_rot={args.w_rot})")
    print()
    print(f"Eval area X:[{args.x_min}, {args.x_max}], Y:[{args.y_min}, {args.y_max}]")
    print(f"Total area A_total      : {A_total:.4f} m^2")
    print(f"Covered area A_covered  : {A_covered:.4f} m^2")
    print(f"Uncovered area A_uncovered: {A_uncovered:.4f} m^2")
    print(f"Coverage ratio C        : {C*100:.2f} %")
    print()
    print(f"Final score J_total     : {J_total:.4f} (alpha={args.alpha}, beta={args.beta})")


if __name__ == "__main__":
    main()
