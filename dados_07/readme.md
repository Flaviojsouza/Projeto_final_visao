# Conjunto de Dados: Sequência 07 (`dados_07/`)

Este diretório armazena todos os dados sensoriais, parâmetros de calibração e referências de verdade terrestre (*Ground Truth*) necessários para a execução e validação do pipeline de Odometria Visual Estéreo e SLAM.

Os arquivos contidos aqui correspondem à **Sequência 07** do **KITTI Vision Benchmark Suite (Odometry Dataset)**, capturada em um ambiente urbano/residencial em formato de circuito fechado (*loop*), o que a torna ideal para testar o acúmulo de erro (*drift*) e a eficácia da correção global via *Loop Closure*.

---

## 📁 Estrutura Interna do Diretório

```text
dados_07/
├── image_0/          # Sequência de 1.101 imagens da câmera estéreo esquerda (000000.png a 001100.png)
├── image_1/          # Sequência de 1.101 imagens da câmera estéreo direita (000000.png a 001100.png)
├── 07.txt            # Poses reais (Ground Truth) da câmera esquerda ao longo de todo o trajeto
├── calib.txt         # Matrizes de projeção calibradas das câmeras do veículo
└── times.txt         # Carimbos de tempo (timestamps) relativos de cada captura
```

---

## 🖼️ Subpastas de Imagens (`image_0/` e `image_1/`)

As duas subpastas contêm os pares de quadros sincronizados capturados pelas câmeras monocromáticas frontais do veículo de aquisição:

* **Nomenclatura e Sincronia:** Cada pasta possui exatamente **1.101 arquivos** no formato PNG sem compressão com perdas, nomeados sequencialmente com 6 dígitos (`000000.png`, `000001.png`, ..., `001100.png`). O arquivo `image_0/000150.png` e o arquivo `image_1/000150.png` representam exatamente o mesmo instante físico no tempo.
* **Sensor Físico:** Duas câmeras industriais *Point Grey Flea 2* (CCD monocromático de $1/2"$, resolução nativa de 1.4 MP), montadas lado a lado no suporte superior do veículo.
* **Pré-processamento (Retificação):** As imagens fornecidas neste diretório já passaram pelo processo de **retificação epipolar** e remoção de distorção radial/tangencial. Isso garante que:
  1. Os planos de imagem das duas câmeras são perfeitamente coplanares.
  2. Um mesmo ponto 3D do mundo real projeta-se exatamente na **mesma coordenada vertical ($v$)** em ambas as imagens ($v_{\text{esq}} = v_{\text{dir}}$), reduzindo a busca de correspondência estéreo a uma linha horizontal 1D.
* **Especificações Técnicas dos Quadros:**
  * **Dimensões:** $1226 \times 370\text{ pixels}$ (Largura $\times$ Altura).
  * **Canais de Cor:** 1 canal (Escala de Cinza — 8 bits, valores de intensidade de `0` a `255`).
  * **Taxa de Captura:** $10\text{ Hz}$ (um novo par estéreo a cada $0.1\text{ segundos}$).

---

## 📄 Detalhamento dos Arquivos de Metadados

### 1. `calib.txt` (Calibração Intrínseca e Extrínseca)

Contém as matrizes de projeção $3 \times 4$ já retificadas para as quatro câmeras do veículo (`P0`, `P1`, `P2`, `P3`). Neste projeto, utilizamos exclusivamente as duas câmeras monocromáticas (`P0` e `P1`).

* **Formato do Arquivo:** Cada linha inicia com o identificador da câmera seguido por **12 números em notação científica** (representando a matriz $3 \times 4$ achatada em ordem *row-major*):
  ```text
  P0: 7.070912e+02 0.000000e+00 6.018873e+02 0.000000e+00 0.000000e+00 7.070912e+02 1.831104e+02 0.000000e+00 0.000000e+00 0.000000e+00 1.000000e+00 0.000000e+00
  P1: 7.070912e+02 0.000000e+00 6.018873e+02 -3.798145e+02 0.000000e+00 7.070912e+02 1.831104e+02 0.000000e+00 0.000000e+00 0.000000e+00 1.000000e+00 0.000000e+00
  ```

* **Interpretação Matemática das Matrizes:**
  A matriz de projeção $P_i$ relaciona um ponto no sistema de coordenadas da câmera de referência $\mathbf{X} = [X, Y, Z, 1]^T$ ao pixel $\mathbf{x} = [u, v, 1]^T$:

  $$P_0 = \begin{bmatrix} f_x & 0 & c_x & 0 \\ 0 & f_y & c_y & 0 \\ 0 & 0 & 1 & 0 \end{bmatrix}, \qquad P_1 = \begin{bmatrix} f_x & 0 & c_x & -f_x \cdot b \\ 0 & f_y & c_y & 0 \\ 0 & 0 & 1 & 0 \end{bmatrix}$$

  A partir desses valores extraídos de `calib.txt`, o sistema obtém:
  * **Distância Focal ($f_x = f_y$):** $707.0912\text{ pixels}$
  * **Centro Óptico / Ponto Principal ($c_x, c_y$):** $(601.8873, \; 183.1104)\text{ pixels}$
  * **Linha de Base Estéreo (*Baseline* $b$):** Calculada diretamente a partir do termo $P_1[0, 3]$:
    $$b = \frac{-P_1[0, 3]}{f_x} = \frac{379.8145}{707.0912} \approx 0.53715\text{ metros } (\approx 53.7\text{ cm})$$

---

### 2. `07.txt` (*Ground Truth* de Trajetória)

Armazena a pose real e absoluta da câmera esquerda (`image_0`) em cada um dos 1.101 instantes de tempo, servindo como gabarito oficial para o módulo `metricas.py` e para a plotagem de referência em `comparacao_trajetoria.png`.

* **Origem dos Dados:** Gerado por um sistema inercial/GPS diferencial de alta precisão (**OXTS RT 3003**) embarcado no veículo, devidamente transformado para o sistema de coordenadas da câmera `image_0`.
* **Formato do Arquivo:** Contém **1.101 linhas**, onde cada linha corresponde a um quadro (`0` a `1100`) e possui **12 valores em ponto flutuante**. Esses 12 valores representam as três primeiras linhas de uma matriz de transformação homogênea $T \in SE(3)$ ($4 \times 4$), onde a última linha é implicitamente $[0, 0, 0, 1]$:

  $$T_{\text{GT}} = \begin{bmatrix} r_{11} & r_{12} & r_{13} & t_x \\ r_{21} & r_{22} & r_{23} & t_y \\ r_{31} & r_{32} & r_{33} & t_z \\ 0 & 0 & 0 & 1 \end{bmatrix}$$

* **Convenção de Eixos (Sistema de Coordenadas da Câmera KITTI):**
  * **$X$ ($t_x$):** Aponta para a **direita** do veículo (movimento lateral).
  * **$Y$ ($t_y$):** Aponta para **baixo** (em direção ao solo/asfalto).
  * **$Z$ ($t_z$):** Aponta para a **frente** (direção do eixo óptico e do deslocamento principal do carro).
  * *Nota:* No quadro inicial (`000000.png`), a pose é a matriz identidade ($R = I_3$, $\mathbf{t} = [0, 0, 0]^T$).

---

### 3. `times.txt` (Carimbos de Tempo)

Registra o instante exato de captura de cada par de imagens em segundos, contado a partir do início da gravação.

* **Formato do Arquivo:** **1.101 linhas**, cada uma contendo um único número em notação científica (ex.: `0.000000e+00`, `1.036130e-01`, `2.072590e-01`, ...).
* **Uso no Pipeline:** Permite calcular o intervalo $\Delta t = t_k - t_{k-1}$ entre quadros consecutivos (aproximadamente $0.10\text{ s}$) para estimar velocidades lineares/angulares e sincronizar a análise temporal do percurso (duração total de aproximadamente $114.1\text{ segundos}$ e extensão total percorrida de $\approx 694.7\text{ metros}$).

---

## 🔄 Como os Dados Alimentam o Projeto

1. **Leitura Inicial:** O script `main.py` lê `calib.txt` uma única vez na inicialização para montar a matriz intrínseca $K$ e calcular o *baseline* $b$.
2. **Loop Sequencial:** A cada iteração $k \in [0, 1100]$, o sistema carrega simultaneamente `image_0/{k:06d}.png` e `image_1/{k:06d}.png` para realizar a triangulação estéreo e o rastreamento temporal em `odometria.py`.
3. **Avaliação Final:** Ao término do percurso e após a otimização do grafo de poses, o módulo `metricas.py` carrega `07.txt` para alinhar e calcular os erros de translação e rotação (ATE e RPE) das trajetórias estimadas.