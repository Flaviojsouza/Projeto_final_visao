from pathlib import Path
import cv2
import numpy as np


def carregar_calibracao(caminho_calib: Path):
    """Lê P0 e P1 do calib.txt do KITTI e extrai K e a linha de base b (em metros)."""
    linhas = {}
    with open(caminho_calib, "r", encoding="utf-8") as f:
        for linha in f:
            if ":" in linha:
                chave, vals = linha.split(":", 1)
                linhas[chave.strip()] = np.fromstring(vals, sep=" ").reshape(3, 4)

    P0 = linhas["P0"]
    P1 = linhas["P1"]
    K = P0[:, :3].copy()
    fu = K[0, 0]
    baseline = -P1[0, 3] / fu  # b ~ 0.537 m no KITTI
    return K, baseline, P0, P1


def carregar_ground_truth(caminho_gt: Path):
    """Carrega poses 4x4 do ground truth oficial do KITTI (T_mundo_cam)."""
    poses = []
    with open(caminho_gt, "r", encoding="utf-8") as f:
        for linha in f:
            vals = np.fromstring(linha, sep=" ")
            if vals.size == 12:
                T = np.eye(4, dtype=np.float64)
                T[:3, :] = vals.reshape(3, 4)
                poses.append(T)
    return np.array(poses)


def inverter_se3(T: np.ndarray) -> np.ndarray:
    """Inverte rigidamente uma matriz homogênea 4x4 em SE(3)."""
    R = T[:3, :3]
    t = T[:3, 3]
    T_inv = np.eye(4, dtype=np.float64)
    T_inv[:3, :3] = R.T
    T_inv[:3, 3] = -R.T @ t
    return T_inv


class OdometriaVisualEstereo:
    def __init__(self, K: np.ndarray, baseline: float, nfeatures: int = 3000):
        self.K = K
        self.fu = K[0, 0]
        self.fv = K[1, 1]
        self.cu = K[0, 2]
        self.cv = K[1, 2]
        self.baseline = baseline

        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        self.sift = cv2.SIFT_create(nfeatures=nfeatures)
        self.bf = cv2.BFMatcher(cv2.NORM_L2)

    def _extrair(self, img_gray: np.ndarray):
        eq = self.clahe.apply(img_gray)
        kps, des = self.sift.detectAndCompute(eq, None)
        pts = np.array([kp.pt for kp in kps], dtype=np.float32)
        return pts, des

    def _casar_mutuo(self, des1, des2, ratio: float = 0.75):
        if des1 is None or des2 is None or len(des1) < 2 or len(des2) < 2:
            return []
        m12 = self.bf.knnMatch(des1, des2, k=2)
        m21 = self.bf.knnMatch(des2, des1, k=2)

        inv = {}
        for par in m21:
            if len(par) == 2 and par[0].distance < ratio * par[1].distance:
                inv[par[0].queryIdx] = par[0].trainIdx

        bons = []
        for par in m12:
            if len(par) == 2 and par[0].distance < ratio * par[1].distance:
                i, j = par[0].queryIdx, par[0].trainIdx
                if inv.get(j) == i:
                    bons.append((i, j))
        return bons

    def triangular_estereo(self, img_L: np.ndarray, img_R: np.ndarray, z_min: float = 1.0, z_max: float = 60.0):
        """
        Extrai features SIFT de L e R, aplica restrição epipolar horizontal
        e retorna pontos 3D no referencial da câmera esquerda junto com seus índices e descritores.
        """
        ptsL, desL = self._extrair(img_L)
        ptsR, desR = self._extrair(img_R)
        matches = self._casar_mutuo(desL, desR, ratio=0.75)

        pts3d = []
        indices_L = []
        for i, j in matches:
            uL, vL = ptsL[i]
            uR, vR = ptsR[j]
            # Câmeras retificadas: mesma linha vertical e disparidade positiva
            if abs(vL - vR) > 1.5:
                continue
            disp = uL - uR
            if disp <= 1.0:
                continue
            Z = (self.fu * self.baseline) / disp
            if not (z_min <= Z <= z_max):
                continue
            X = (uL - self.cu) * Z / self.fu
            Y = (vL - self.cv) * Z / self.fv
            pts3d.append([X, Y, Z])
            indices_L.append(i)

        return (
            np.array(pts3d, dtype=np.float64),
            ptsL,
            desL,
            np.array(indices_L, dtype=np.int32),
        )

    def estimar_movimento(self, pts3d_prev, desL_prev, idxL_prev, ptsL_curr, desL_curr):
        """
        Estima T_prev_curr (transformação da câmera anterior para a atual) via PnP + LM.
        Retorna T_prev_curr (4x4), num_inliers e máscara de inliers.
        """
        if len(idxL_prev) < 15:
            return np.eye(4), 0, np.array([])

        des_3d = desL_prev[idxL_prev]
        matches_t = self._casar_mutuo(des_3d, desL_curr, ratio=0.75)
        if len(matches_t) < 12:
            return np.eye(4), 0, np.array([])

        obj_pts = np.array([pts3d_prev[q] for q, _ in matches_t], dtype=np.float64)
        img_pts = np.array([ptsL_curr[t] for _, t in matches_t], dtype=np.float64)

        ok, rvec, tvec, inliers = cv2.solvePnPRansac(
            obj_pts,
            img_pts,
            self.K,
            None,
            iterationsCount=1000,
            reprojectionError=2.0,
            confidence=0.999,
            flags=cv2.SOLVEPNP_EPNP,
        )
        if not ok or inliers is None or len(inliers) < 10:
            return np.eye(4), 0, np.array([])

        inl = inliers.ravel()
        rvec, tvec = cv2.solvePnPRefineLM(obj_pts[inl], img_pts[inl], self.K, None, rvec, tvec)

        R, _ = cv2.Rodrigues(rvec)
        # PnP retorna X_curr = R * X_prev + t -> T_curr_prev
        T_curr_prev = np.eye(4, dtype=np.float64)
        T_curr_prev[:3, :3] = R
        T_curr_prev[:3, 3] = tvec.ravel()

        # Queremos T_prev_curr tal que Pose_mundo_curr = Pose_mundo_prev @ T_prev_curr
        T_prev_curr = inverter_se3(T_curr_prev)
        return T_prev_curr, len(inl), inl

    def executar_sequencia(self, dir_dados: Path, max_frames: int = None, passo_kf: int = 2):
        """
        Processa a sequência estéreo e retorna:
        - poses_mundo: lista de matrizes 4x4 (T_mundo_cam) para cada frame processado
        - keyframes: lista de dicionários com dados dos keyframes para Loop Closure e mapa 3D
        """
        imgs_L = sorted((dir_dados / "image_0").glob("*.png"))
        imgs_R = sorted((dir_dados / "image_1").glob("*.png"))
        if max_frames is not None:
            imgs_L = imgs_L[:max_frames]
            imgs_R = imgs_R[:max_frames]

        pose_atual = np.eye(4, dtype=np.float64)
        poses_mundo = [pose_atual.copy()]
        keyframes = []

        imgL_prev = cv2.imread(str(imgs_L[0]), cv2.IMREAD_GRAYSCALE)
        imgR_prev = cv2.imread(str(imgs_R[0]), cv2.IMREAD_GRAYSCALE)
        pts3d_prev, ptsL_prev, desL_prev, idxL_prev = self.triangular_estereo(imgL_prev, imgR_prev)

        keyframes.append({
            "id_kf": 0,
            "frame_idx": 0,
            "pose": pose_atual.copy(),
            "pts3d_local": pts3d_prev,
            "pts2d": ptsL_prev[idxL_prev],
            "des": desL_prev[idxL_prev],
            "caminho_img": str(imgs_L[0]),
        })

        for k in range(1, len(imgs_L)):
            imgL_curr = cv2.imread(str(imgs_L[k]), cv2.IMREAD_GRAYSCALE)
            imgR_curr = cv2.imread(str(imgs_R[k]), cv2.IMREAD_GRAYSCALE)

            pts3d_curr, ptsL_curr, desL_curr, idxL_curr = self.triangular_estereo(imgL_curr, imgR_curr)
            T_rel, n_inl, _ = self.estimar_movimento(
                pts3d_prev, desL_prev, idxL_prev, ptsL_curr, desL_curr
            )

            pose_atual = pose_atual @ T_rel
            poses_mundo.append(pose_atual.copy())

            if k % passo_kf == 0:
                keyframes.append({
                    "id_kf": len(keyframes),
                    "frame_idx": k,
                    "pose": pose_atual.copy(),
                    "pts3d_local": pts3d_curr,
                    "pts2d": ptsL_curr[idxL_curr],
                    "des": desL_curr[idxL_curr],
                    "caminho_img": str(imgs_L[k]),
                })

            if k % 100 == 0 or k == len(imgs_L) - 1:
                pos = pose_atual[:3, 3]
                print(f"[VO] Frame {k:04d}/{len(imgs_L)-1:04d} | Inliers PnP: {n_inl:3d} | Pos: ({pos[0]:.1f}, {pos[1]:.1f}, {pos[2]:.1f}) m")

            pts3d_prev, ptsL_prev, desL_prev, idxL_prev = pts3d_curr, ptsL_curr, desL_curr, idxL_curr

        return np.array(poses_mundo), keyframes