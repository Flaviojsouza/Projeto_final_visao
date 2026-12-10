# Sistema de Odometria Visual Estéreo e SLAM com Fechamento de Ciclo (*Loop Closure*)

Este repositório contém a implementação completa de um pipeline de **Localização e Mapeamento Simultâneos (SLAM — *Simultaneous Localization and Mapping*)** baseado em visão estéreo passiva, desenvolvido como projeto final da disciplina de Visão Computacional. 

O sistema é projetado para estimar, em tempo de execução sequencial, a trajetória tridimensional de um veículo autônomo em movimento e reconstruir a estrutura geométrica do ambiente ao seu redor. Para solucionar o problema clássico do acúmulo de erro de integração (*drift*) inerente à odometria visual pura, o projeto integra um *Back-End* de reconhecimento de lugares (*Loop Closure*) acoplado a um otimizador não linear de grafo de poses (*Pose Graph Optimization*).

---

## 🎯 Ideia Central e Motivação

Na navegação autônoma sem dependência de sinais externos (como GPS), um robô ou veículo precisa responder simultaneamente a duas perguntas fundamentais: **"Onde eu estou?"** (Localização) e **"Como é o ambiente ao meu redor?"** (Mapeamento).

1. **O Problema da Odometria Pura:** Ao estimar o movimento calculando apenas a transformação relativa entre o instante $t-1$ e o instante $t$, pequenos erros de medição na extração de características e na triangulação se somam a cada novo quadro. Com o passar do tempo, a trajetória estimada diverge significativamente da trajetória real (*drift* translacional e angular), distorcendo também o mapa 3D gerado (`mapa_3d_sem_loop.ply`).
2. **A Solução via SLAM e *Loop Closure*:** A ideia central deste projeto é dotar o sistema de memória visual. Quando o veículo completa uma volta e retorna a uma região previamente visitada, o módulo de detecção de ciclo identifica a correspondência visual e geométrica entre o quadro atual e o quadro histórico. Essa informação cria uma restrição rígida de fechamento no grafo de poses, permitindo que um algoritmo de otimização redistribua todo o erro acumulado ao longo do percurso, alinhando a trajetória final ao percurso real e corrigindo globalmente a nuvem de pontos (`mapa_3d_com_loop.ply`).

---

## 📁 Estrutura de Pastas e Arquivos

A arquitetura do projeto `Projeto_final_visao` foi organizada de forma modular para separar os dados brutos, os motores matemáticos de processamento, os scripts de orquestração e os artefatos visuais de saída:

```text
Projeto_final_visao/
├── dados_07/                       # Conjunto de dados (Sequência 07 do KITTI Odometry Benchmark)
│   ├── image_0/                    # Sequência de quadros da câmera esquerda (monocromática/retificada)
│   ├── image_1/                    # Sequência de quadros da câmera direita (monocromática/retificada)
│   ├── 07.txt                      # Ground Truth oficial (matrizes de pose reais 3x4 para avaliação)
│   ├── calib.txt                   # Parâmetros de calibração intrínseca e extrínseca das câmeras
│   └── times.txt                   # Carimbos de tempo (timestamps) em segundos para cada frame
├── modulos/                        # Pacote Python contendo o núcleo algorítmico do SLAM
│   ├── __init__.py                 # Inicializador do pacote de módulos
│   ├── odometria.py                # Front-End: extração de features, casamento estéreo/temporal e PnP
│   ├── loop_closure.py             # Detecção de revisita de locais e validação geométrica de ciclos
│   ├── pose_graph.py               # Back-End: construção e otimização não linear do grafo de poses
│   └── metricas.py                 # Cálculo de erros (ATE, RPE) comparando estimativas com o Ground Truth
├── resultados/                     # Diretório de saída gerado automaticamente após a execução
│   ├── comparacao_trajetoria.png   # Gráfico 2D (plano X-Z) comparando Ground Truth, Odometria e SLAM
│   ├── evidencia_loop_closure.png  # Visualização lado a lado dos inliers que comprovam o fechamento
│   ├── mapa_3d_sem_loop.ply        # Nuvem de pontos 3D reconstruída antes da otimização (com drift)
│   ├── mapa_3d_com_loop.ply        # Nuvem de pontos 3D corrigida globalmente após o Loop Closure
│   └── mapa_3d_interativo.html     # Visualização web interativa da trajetória e estrutura 3D
├── main.py                         # Script orquestrador principal que executa todo o pipeline SLAM
├── visualizador_3d.py              # Ferramenta dedicada para renderização e inspeção dos arquivos .ply
└── requirements.txt                # Especificação das bibliotecas e dependências do ambiente Python
```

> **Nota de Documentação:** Os detalhes internos de implementação, assinaturas de funções e estruturas de dados específicas das pastas `dados_07/`, `modulos/` e `resultados/` serão documentados individualmente em arquivos `README.md` dedicados dentro de cada respectivo diretório.

---

## ⚙️ Como o Projeto Foi Feito (Arquitetura e Fluxo de Execução)

O sistema foi construído seguindo a divisão clássica da literatura de SLAM moderno em **Front-End** (processamento sensorial e rastreamento local) e **Back-End** (consistência global e otimização). O fluxo orquestrado pelo `main.py` segue as seguintes etapas:

### Etapa 1: Inicialização e Leitura de Calibração
O sistema lê o arquivo `calib.txt` da pasta `dados_07/` para extrair as matrizes de projeção $P_0$ (câmera esquerda) e $P_1$ (câmera direita). A partir delas, são recuperados a distância focal ($f_x, f_y$), o centro óptico ($c_x, c_y$) e a linha de base física ($b$) entre os sensores.

### Etapa 2: Percepção Estéreo e Reconstrução Local (*Frame* $t$)
Para cada novo par de imagens carregado de `image_0` e `image_1`:
1. **Detecção de Pontos de Interesse:** Um extrator de características locais (como ORB/SIFT) identifica cantos e regiões de alto gradiente em ambas as imagens.
2. **Casamento Estéreo (*Stereo Matching*):** Os descritores da imagem esquerda são comparados com os da imagem direita. Como as imagens já estão epipolarmente retificadas, a busca é restrita à mesma linha horizontal ($y_L \approx y_R$), filtrando correspondências inválidas.
3. **Triangulação 3D:** Calcula-se a disparidade $d = u_L - u_R$ para cada par válido e projeta-se o ponto no sistema de coordenadas 3D da câmera atual. Pontos muito próximos ou excessivamente distantes (onde a disparidade tende a zero e o erro de profundidade cresce quadraticamente) são descartados.

### Etapa 3: Rastreamento Temporal e Odometria Visual (`odometria.py`)
1. **Casamento Temporal:** Os pontos 3D reconstruídos no instante $t-1$ são associados aos pontos 2D detectados na imagem esquerda no instante $t$ através da comparação de seus descritores visuais.
2. **Estimativa de Movimento (PnP + RANSAC):** Com um conjunto de correspondências 3D-2D, resolve-se o problema *Perspective-n-Point* (PnP) dentro de um laço **RANSAC** (*Random Sample Consensus*). Isso permite calcular a matriz de rotação $R$ e o vetor de translação $t$ da câmera, isolando *outliers* causados por objetos dinâmicos na cena (como carros em movimento ou pedestres) e falsos casamentos.
3. **Integração de Pose:** A transformação relativa $T_{t-1, t}$ é concatenada à pose global anterior para atualizar a posição atual do veículo.

### Etapa 4: Detecção de Fechamento de Ciclo (`loop_closure.py`)
1. **Banco de Memória Visual:** A cada passo, os descritores e pontos 3D do quadro atual são armazenados em um histórico.
2. **Busca de Similaridade:** Quando o veículo avança o suficiente (ignorando quadros imediatamente adjacentes para evitar falsos positivos temporais), o sistema compara o quadro atual com quadros antigos.
3. **Verificação Geométrica:** Ao encontrar um candidato com alta taxa de casamento de descritores, o sistema executa um teste geométrico rigoroso (PnP + RANSAC entre o quadro atual e o quadro candidato). Se o número de *inliers* geométricos superar o limiar estabelecido, um **Loop Closure** é confirmado e a imagem `evidencia_loop_closure.png` é gerada para registro.

### Etapa 5: Otimização do Grafo de Poses (`pose_graph.py`)
1. **Modelagem do Grafo:** Cada pose estimada da câmera torna-se um vértice (nó) no grafo. As transformações sequenciais da odometria formam as arestas principais, e a transformação descoberta no *Loop Closure* é adicionada como uma aresta de fechamento de longo alcance.
2. **Otimização Não Linear:** Um solver de mínimos quadrados não lineares ajusta simultaneamente todas as poses do trajeto para minimizar a inconsistência entre as arestas de odometria e a restrição de fechamento do ciclo.

### Etapa 6: Avaliação e Geração de Artefatos (`metricas.py` e `visualizador_3d.py`)
Por fim, o sistema compara as trajetórias (com e sem otimização) contra o *Ground Truth* (`07.txt`), exporta os gráficos comparativos, gera as nuvens de pontos `mapa_3d_sem_loop.ply` e `mapa_3d_com_loop.ply` e constrói a visualização interativa em HTML.

---

## 📚 Fundamentos Teóricos Aplicados

O desenvolvimento deste projeto apoia-se nos seguintes pilares da Visão Computacional, Geometria Projetiva e Robótica Probabilística:

### 1. Modelo de Câmera Pinhole e Geometria Epipolar Estéreo
As câmeras seguem o modelo projetivo *pinhole*, onde um ponto no espaço 3D $\mathbf{X} = [X, Y, Z]^T$ é projetado no plano da imagem em coordenadas de pixel $\mathbf{x} = [u, v]^T$ através da matriz intrínseca $K$:

$$
s \begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} X \\ Y \\ Z \end{bmatrix}
$$

Em um sistema estéreo retificado com distância física entre os centros ópticos igual a $b$ (*baseline*), a profundidade $Z$ é inversamente proporcional à disparidade horizontal $d = u_L - u_R$:

$$
Z = \frac{f_x \cdot b}{d}, \qquad X = \frac{(u_L - c_x) \cdot Z}{f_x}, \qquad Y = \frac{(v_L - c_y) \cdot Z}{f_y}
$$

### 2. Grupos de Lie $SE(3)$ e Transformações Rígidas
O movimento do veículo no espaço tridimensional possui 6 Graus de Liberdade (6-DoF: 3 de rotação e 3 de translação) e é representado por matrizes de transformação homogênea pertencentes ao Grupo Euclidiano Especial $SE(3)$:

$$
T = \begin{bmatrix} R & \mathbf{t} \\ \mathbf{0}^T & 1 \end{bmatrix} \in SE(3), \quad \text{onde } R \in SO(3) \; (R^T R = I, \; \det(R) = 1) \text{ e } \mathbf{t} \in \mathbb{R}^3
$$

A atualização da pose global $T_t$ no instante $t$ ocorre por composição matricial: $T_t = T_{t-1} \cdot T_{t-1, t}$.

### 3. Extração e Descrição de Características Locais
Utilização de detectores de pontos-chave invariantes à escala e rotação (como **ORB** — *Oriented FAST and Rotated BRIEF*), que combinam a detecção rápida de cantos via teste de segmento acelerado (FAST) com descritores binários robustos comparados rapidamente através da **Distância de Hamming**.

### 4. Estimação Robusta (PnP + RANSAC)
Para estimar a pose relativa a partir de $N$ correspondências entre pontos 3D conhecidos e suas projeções 2D, minimiza-se o **Erro de Reprojeção**:

$$
\arg\min_{R, \mathbf{t}} \sum_{i=1}^{N} \left\| \mathbf{x}_i - \pi(K (R \mathbf{X}_i + \mathbf{t})) \right\|_2^2
$$

O algoritmo **RANSAC** envolve esse estimador selecionando subconjuntos mínimos aleatórios de pontos, calculando hipóteses de pose e avaliando quantos pontos do conjunto total concordam com a hipótese dentro de uma tolerância em pixels, garantindo imunidade a *outliers*.

### 5. Otimização de Grafo de Poses (*Pose Graph Optimization*)
O problema de correção global é formulado como a minimização de uma função de custo de mínimos quadrados não lineares sobre o conjunto de todas as poses $\mathbf{x} = \{T_0, T_1, \dots, T_n\}$:

$$
\mathbf{x}^* = \arg\min_{\mathbf{x}} \sum_{\langle i, j \rangle \in \mathcal{C}} \mathbf{e}_{ij}(\mathbf{x}_i, \mathbf{x}_j)^T \Omega_{ij} \mathbf{e}_{ij}(\mathbf{x}_i, \mathbf{x}_j)
$$

Onde $\mathbf{e}_{ij}$ representa o vetor de erro (resíduo na álgebra de Lie $\mathfrak{se}(3)$) entre a transformação relativa medida $Z_{ij}$ e a transformação predita pelas poses atuais $(T_i^{-1} T_j)$, ponderado pela matriz de informação $\Omega_{ij}$ (inversa da covariância).

### 6. Métricas de Avaliação de Trajetória
* **ATE (*Absolute Trajectory Error*):** Mede a consistência global da trajetória calculando a distância euclidiana (RMSE) entre cada pose estimada e a pose correspondente no *Ground Truth* após alinhamento.
* **RPE (*Relative Pose Error*):** Mede a precisão local da odometria avaliando o erro de translação e rotação em intervalos fixos de deslocamento.

---

## 📸 Especificações do Dataset (`dados_07`)

Os dados utilizados no projeto correspondem à **Sequência 07** do **KITTI Vision Benchmark Suite (Odometry Dataset)**, um dos conjuntos de dados mais consolidados para pesquisa em condução autônoma e visão robótica.

* **Identificação:** KITTI Odometry Benchmark — Sequência `07`.
* **Características do Cenário:** Trajeto em área urbana/residencial fechada (em formato de circuito/anel), contendo vias asfaltadas, cruzamentos, residências, vegetação densa e veículos estacionados. Essa topologia em circuito fechado torna a sequência ideal para validar algoritmos de *Loop Closure*.
* **Total de Quadros:** `1.101` pares de imagens estéreo (indexados de `000000.png` a `001100.png`).
* **Duração e Taxa de Aquisição:** Aproximadamente `110 segundos` de gravação contínua capturados a uma frequência de $10\text{ Hz}$ ($10\text{ frames por segundo}$), conforme registrado em `times.txt`.
* **Sensores de Imagem:** Duas câmeras monocromáticas industriais *Point Grey Flea 2* (1.4 Megapixels, sensor CCD de $1/2"$), montadas horizontalmente no teto do veículo de coleta.
* **Distância entre as Câmeras (*Baseline*):** $b \approx 0.537\text{ m}$ ($\approx 54\text{ cm}$ de separação horizontal rigorosamente calibrada entre a câmera esquerda `image_0` e a câmera direita `image_1`).
* **Resolução e Formato das Imagens:** Imagens em escala de cinza (8 bits), retificadas e sem distorção radial, com dimensões de $1226 \times 370\text{ pixels}$ (padrão da sequência 07 após retificação).
* **Parâmetros Intrínsecos Principais (extraídos de `calib.txt`):**
  * Distância focal ($f_x = f_y$): $\approx 707.0912\text{ pixels}$.
  * Ponto principal ($c_x, c_y$): $\approx (601.8873, \; 183.1104)\text{ pixels}$.
* **Referência de Verdade (*Ground Truth* - `07.txt`):** Trajetória de referência obtida por um sistema de localização de alta precisão **OXTS RT 3003**, que funde dados de GPS diferencial (RTK) com uma Unidade de Medição Inercial (IMU) de 6 eixos.

---

## 🔧 Parâmetros Críticos do Sistema

O comportamento e a precisão do pipeline são governados por um conjunto de hiperparâmetros calibrados para a escala urbana do dataset KITTI:

| Categoria | Parâmetro | Descrição e Impacto no Sistema |
| :--- | :--- | :--- |
| **Extração de Features** | `nfeatures` (Número máximo de pontos) | Define o limite de *keypoints* detectados por frame (ex.: `2000` a `3000`). Valores maiores aumentam a densidade do mapa 3D, mas elevam o custo computacional. |
| **Casamento Estéreo** | `ratio_thresh` (Teste de Razão de Lowe) | Limiar (ex.: `0.70` – `0.75`) usado para filtrar correspondências ambíguas comparando a distância do melhor vizinho com a do segundo melhor. |
| **Triangulação 3D** | `min_disparity` / `max_depth` | Filtra pontos muito distantes (ex.: $Z > 40\text{m}$ ou $50\text{m}$). Em visão estéreo com *baseline* de $54\text{ cm}$, pontos muito distantes possuem disparidade sub-pixel ruidosa e degradam a estimativa de rotação. |
| **RANSAC (PnP)** | `reprojectionError` / `confidence` | Tolerância máxima em pixels (ex.: `1.0` a `2.0 px`) para considerar um ponto como *inlier* durante a estimativa de pose, com nível de confiança de `99.9%`. |
| **Loop Closure** | `min_frame_gap` | Intervalo mínimo de quadros (ex.: `150` a `200` frames) entre o quadro atual e os candidatos históricos, evitando que o sistema detecte ciclos triviais com quadros recentes. |
| **Loop Closure** | `min_loop_inliers` | Número mínimo de correspondências geometricamente consistentes (após RANSAC) exigido para confirmar uma revisita real e evitar falsos positivos catastróficos no grafo. |
| **Mapeamento 3D** | `voxel_size` (Downsampling) | Tamanho da grade de subamostragem espacial usada na exportação dos arquivos `.ply` para manter a nuvem de pontos leve e sem redundância excessiva. |

---

## 🚀 Instalação e Execução

### 1. Preparação do Ambiente
Recomenda-se o uso de um ambiente virtual Python (`venv` ou `conda`). Instale todas as dependências listadas no arquivo `requirements.txt`:

```bash
pip install -r requirements.txt
```
*(Principais bibliotecas utilizadas: `opencv-python`, `numpy`, `scipy`, `matplotlib`, `open3d` / `plotly`).*

### 2. Execução do Pipeline Completo
Certifique-se de que a pasta `dados_07/` esteja devidamente populada com as subpastas `image_0/`, `image_1/` e os arquivos `calib.txt`, `times.txt` e `07.txt`. Em seguida, execute o script principal na raiz do projeto:

```bash
python main.py
```
Durante a execução, o terminal exibirá o progresso quadro a quadro, os alertas de detecção de *Loop Closure* e o relatório quantitativo das métricas de erro (ATE/RPE) antes e depois da otimização. Todos os arquivos resultantes serão salvos automaticamente na pasta `resultados/`.

### 3. Visualização e Inspeção 3D
Para explorar interativamente os modelos tridimensionais reconstruídos (`mapa_3d_sem_loop.ply` e `mapa_3d_com_loop.ply`), abra o arquivo `resultados/mapa_3d_interativo.html` em qualquer navegador para rotacionar e inspecionar a trajetória e a nuvem de pontos.