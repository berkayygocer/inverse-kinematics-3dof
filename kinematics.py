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


def inverse_kinematics(x, y, z, elbow_up=True):
    """Hedef (x, y, z) noktası için eklem açılarını (radyan) hesaplar."""
    # 1) Taban açısı: yukarıdan bakış
    theta1 = np.arctan2(y, x)

    # 2) Yandan bakış: 2D probleme indir
    r = np.hypot(x, y)  # √(x² + y²)
    s = z - L1

    # 3) Dirsek açısı: kosinüs teoremi
    D = (r**2 + s**2 - L2**2 - L3**2) / (2 * L2 * L3)
    if abs(D) > 1:
        raise ValueError(f"Hedef erişim dışında: ({x}, {y}, {z})")

    sin3 = np.sqrt(1 - D**2)
    if elbow_up:
        sin3 = -sin3
    theta3 = np.arctan2(sin3, D)

    # 4) Omuz açısı
    theta2 = np.arctan2(s, r) - np.arctan2(L3 * np.sin(theta3),
                                           L2 + L3 * np.cos(theta3))

    return np.array([theta1, theta2, theta3])


if __name__ == "__main__":
    target = np.array([0.15, 0.1, 0.2])
    print("Hedef:          ", target)

    angles = inverse_kinematics(*target, elbow_up=False)
    print("IK açıları (°): ", np.degrees(angles))

    reached = forward_kinematics(*angles)
    print("FK ile kontrol: ", reached)
    print("Doğru mu?       ", np.allclose(target, reached))