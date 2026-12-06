import numpy as np
np.set_printoptions(precision=4, suppress=True)
# Uzuv uzunlukları (metre)
L1 = 0.10  # taban yüksekliği
L2 = 0.15  # üst kol
L3 = 0.10  # ön kol


def forward_kinematics(theta1, theta2, theta3):
    """Eklem açılarından (radyan) uç noktanın (x, y, z) konumunu hesaplar."""
    # Yandan görünüş: 2 uzuvlu düzlemsel kol
    r = L2 * np.cos(theta2) + L3 * np.cos(theta2 + theta3)
    z = L1 + L2 * np.sin(theta2) + L3 * np.sin(theta2 + theta3)

    # Yukarıdan görünüş: r mesafesini θ1 yönüne çevir
    x = r * np.cos(theta1)
    y = r * np.sin(theta1)

    return np.array([x, y, z])


if __name__ == "__main__":
    angles = np.radians([0, 90, 0])
    print(forward_kinematics(*angles))
