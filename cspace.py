import numpy as np
import matplotlib.pyplot as plt

from collision import check_collision


def generate_cspace(resolution=100):

    angles = np.linspace(-np.pi, np.pi, resolution)

    cspace = np.zeros((resolution, resolution))

    for i, theta1 in enumerate(angles):
        for j, theta2 in enumerate(angles):

            if check_collision(theta1, theta2):
                cspace[i, j] = 1

    return angles, cspace


def plot_cspace(angles, cspace):

    plt.figure(figsize=(8, 7))

    plt.imshow(
        cspace.T,
        origin="lower",
        extent=[
            -180, 180,
            -180, 180
        ],
        cmap="gray_r",
        aspect="auto"
    )

    plt.xlabel("Theta 1 (degrees)")
    plt.ylabel("Theta 2 (degrees)")
    plt.title("Configuration Space")

    plt.colorbar(label="Collision (1) / Free (0)")
    plt.show()


if __name__ == "__main__":

    angles, cspace = generate_cspace()

    plot_cspace(angles, cspace)