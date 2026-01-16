import argparse
import numpy as np
import matplotlib.pyplot as plt


def parse_args():
    p = argparse.ArgumentParser(description="planned_path.txt 3D/1D 시각화")
    p.add_argument(
        "--path",
        default="planned_path.txt",
        help="경로 파일 (x y z roll pitch yaw)"
    )
    return p.parse_args()


def main():
    args = parse_args()
    data = np.loadtxt(args.path)
    xyz = data[:, :3]
    x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]

    # 3D 산점도 + 경로
    fig = plt.figure()
    ax = fig.add_subplot(111, projection="3d")
    ax.scatter(x, y, z, s=8)
    ax.plot(x, y, z, linewidth=1)
    ax.set_xlabel("X"); ax.set_ylabel("Y"); ax.set_zlabel("Z")
    ax.set_title("Planned Path (Waypoints + Path)")
    ax.view_init(elev=30, azim=45)
    plt.tight_layout()
    plt.show()

    # X/Y/Z 값 변화를 인덱스 순서로 표시
    idx = np.arange(len(x))
    fig2, axes = plt.subplots(3, 1, figsize=(8, 8), sharex=True)
    axes[0].plot(idx, x); axes[0].set_ylabel("X"); axes[0].set_title("X / Y / Z vs Index")
    axes[1].plot(idx, y); axes[1].set_ylabel("Y")
    axes[2].plot(idx, z); axes[2].set_ylabel("Z"); axes[2].set_xlabel("Index (row number)")
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
