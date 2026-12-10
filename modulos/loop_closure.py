import cv2
import numpy as np
from sklearn.cluster import MiniBatchKMeans
from .odometria import inverter_se3


class DetectorLoopClosure:
    def __init__(self, K: np.ndarray, num_palavras: int = 400, min_gap_kf: int = 80):
        self.K = K
        self.num_palavras = num_palavras
        self.min_gap_kf = min_gap_kf
        self.bf = cv2.BFMatcher(cv2.NORM_L2)

    def _construir_bow(self, keyframes: list):
        """Treina vocabulário visual e calcula vetores TF-IDF normalizados para cada keyframe."""
        todos_des = np.vstack([kf["des"] for kf in keyframes if len(kf["des"]) > 0])
        # Amostra até 60 mil descritores para treinar o vocabulário rapidamente
        if len(todos_des) > 60000:
            rng = np.random.default_rng(42)
            idx = rng.choice(len(todos_des), size=60000, replace=False)
            amostra = todos_des[idx]
        else:
            amostra = todos_des

        kmeans = MiniBatchKMeans(
            n_clusters=self.num_palavras,
            batch_size=2048,
            random_state=42,
            n_init=3,
        )
        kmeans.fit(amostra)

        # Histograma de frequência por keyframe (TF)
        tf = np.zeros((len(keyframes), self.num_palavras), dtype=np.float64)
        for i, kf in enumerate(keyframes):
            if len(kf["des"]) > 0:
                palavras = kmeans.predict(kf["des"])
                hist = np.bincount(palavras, minlength=self.num_palavras)
                tf[i] = hist / (np.sum(hist) + 1e-12)

        # Ponderação IDF (palavras raras pesam mais)
        df = np.sum(tf > 0, axis=0)
        idf = np.log((len(keyframes) + 1.0) / (df + 1.0)) + 1.0
        tfidf = tf * idf

        # Normalização L2 para produto escalar = similaridade de cosseno
        normas = np.linalg.norm(tfidf, axis=1, keepdims=True) + 1e-12
        tfidf_norm = tfidf / normas
        return tfidf_norm

    def _verificar_geometricamente(self, kf_antigo: dict, kf_atual: dict, min_inliers: int = 22):
        """
        Casa descritores SIFT entre kf_antigo (pontos 3D locais) e kf_atual (pontos 2D)
        e resolve PnP + RANSAC para obter a transformação relativa T_antigo_atual.
        """
        des_ant = kf_antigo["des"]
        des_atu = kf_atual["des"]
        if len(des_ant) < 20 or len(des_atu) < 20:
            return None, 0, []

        m12 = self.bf.knnMatch(des_ant, des_atu, k=2)
        m21 = self.bf.knnMatch(des_atu, des_ant, k=2)

        inv = {}
        for par in m21:
            if len(par) == 2 and par[0].distance < 0.75 * par[1].distance:
                inv[par[0].queryIdx] = par[0].trainIdx

        bons = []
        for par in m12:
            if len(par) == 2 and par[0].distance < 0.75 * par[1].distance:
                i, j = par[0].queryIdx, par[0].trainIdx
                if inv.get(j) == i:
                    bons.append((i, j))

        if len(bons) < min_inliers:
            return None, len(bons), []

        obj_pts = np.array([kf_antigo["pts3d_local"][i] for i, _ in bons], dtype=np.float64)
        img_pts = np.array([kf_atual["pts2d"][j] for _, j in bons], dtype=np.float64)

        ok, rvec, tvec, inliers = cv2.solvePnPRansac(
            obj_pts,
            img_pts,
            self.K,
            None,
            iterationsCount=1500,
            reprojectionError=2.5,
            confidence=0.999,
            flags=cv2.SOLVEPNP_EPNP,
        )
        if not ok or inliers is None or len(inliers) < min_inliers:
            return None, 0, []

        inl = inliers.ravel()
        rvec, tvec = cv2.solvePnPRefineLM(obj_pts[inl], img_pts[inl], self.K, None, rvec, tvec)

        R, _ = cv2.Rodrigues(rvec)
        T_atual_antigo = np.eye(4, dtype=np.float64)
        T_atual_antigo[:3, :3] = R
        T_atual_antigo[:3, 3] = tvec.ravel()

        # Queremos T_antigo_atual tal que Pose_atual = Pose_antigo @ T_antigo_atual
        T_antigo_atual = inverter_se3(T_atual_antigo)
        pares_inliers = [bons[idx] for idx in inl]
        return T_antigo_atual, len(inl), pares_inliers

    def detectar_loops(self, keyframes: list, top_k: int = 5, limiar_sim: float = 0.25):
        """
        Retorna lista de arestas de fechamento de loop validadas geometricamente:
        cada item é um dict com id_i, id_j, T_ij, n_inliers, similaridade e pares_inliers.
        """
        print("[Loop] Construindo vocabulário visual (Bag of Visual Words)...")
        tfidf = self._construir_bow(keyframes)
        matriz_sim = tfidf @ tfidf.T

        arestas_loop = []
        n = len(keyframes)

        for j in range(self.min_gap_kf, n):
            sims = matriz_sim[j, : j - self.min_gap_kf]
            if len(sims) == 0:
                continue

            candidatos = np.argsort(sims)[::-1][:top_k]
            melhor_loop = None

            for i in candidatos:
                if sims[i] < limiar_sim:
                    break
                T_ij, n_inl, pares = self._verificar_geometricamente(keyframes[i], keyframes[j])
                if T_ij is not None:
                    # Filtro de sanidade: em um loop válido, a distância relativa não deve passar de 25 m
                    dist_rel = np.linalg.norm(T_ij[:3, 3])
                    if dist_rel < 25.0:
                        if melhor_loop is None or n_inl > melhor_loop["n_inliers"]:
                            melhor_loop = {
                                "id_i": int(i),
                                "id_j": int(j),
                                "frame_i": keyframes[i]["frame_idx"],
                                "frame_j": keyframes[j]["frame_idx"],
                                "T_ij": T_ij,
                                "n_inliers": int(n_inl),
                                "similaridade": float(sims[i]),
                                "pares_inliers": pares,
                            }

            if melhor_loop is not None:
                arestas_loop.append(melhor_loop)
                print(
                    f"[Loop] Fechamento detectado! KF {melhor_loop['id_i']} (Frame {melhor_loop['frame_i']}) "
                    f"<-> KF {melhor_loop['id_j']} (Frame {melhor_loop['frame_j']}) | "
                    f"Sim: {melhor_loop['similaridade']:.3f} | Inliers: {melhor_loop['n_inliers']}"
                )

        return arestas_loop