# Artefatos de Saída e Análise de Resultados (`resultados/`)

Este diretório armazena todos os produtos visuais, gráficos comparativos e reconstruções tridimensionais gerados automaticamente após a execução completa do pipeline de SLAM (`main.py`).

Os arquivos contidos aqui permitem auditar o comportamento do algoritmo em duas frentes complementares: **precisão de localização** (quão fiel é a trajetória estimada em relação ao percurso real) e **consistência de mapeamento** (quão coerente é a estrutura 3D reconstruída antes e depois do fechamento de ciclo).

## 📁 Estrutura Interna do Diretório

```
resultados/
├── comparacao_trajetoria.png     # Gráfico 2D (plano X-Z) comparando Ground Truth, Odometria e SLAM
├── evidencia_loop_closure.png    # Prova visual do casamento de features entre início e fim do ciclo
├── mapa_3d_sem_loop.ply          # Nuvem de pontos 3D reconstruída apenas com odometria (com drift)
├── mapa_3d_com_loop.ply          # Nuvem de pontos 3D corrigida após a otimização do grafo de poses
└── mapa_3d_interativo.html       # Visualização web interativa 3D da trajetória e do ambiente

```

## 📊 Explicação e Análise Detalhada dos Resultados

### 1. `comparacao_trajetoria.png` (Análise de Trajetória no Plano $X\text{-}Z$)

Este gráfico apresenta a projeção ortográfica superior (vista de topo, equivalente a uma planta baixa) do movimento do veículo ao longo dos 1.101 quadros da Sequência 07 do KITTI.

* **Significado dos Eixos:**
  * **Eixo Horizontal ($X$ em metros):** Deslocamento lateral do veículo (esquerda/direita).
  * **Eixo Vertical ($Z$ em metros):** Deslocamento longitudinal do veículo (frente/trás).
  * *(Nota: O eixo $Y$, correspondente à altitude/elevação, é omitido nesta vista 2D por apresentar variação mínima em vias urbanas planas).*

* **Interpretação das Curvas Plotadas:**
  1. **Linha Preta Tracejada (*Ground Truth*):** Representa a trajetória real e exata registrada pelo sistema GPS/IMU de alta precisão (`dados_07/07.txt`). Como a Sequência 07 é um circuito fechado, o ponto final (estrela preta) retorna quase exatamente à origem $(0, 0)$ onde o percurso começou.
  2. **Linha Azul (*Sem Loop Closure* / Odometria Pura):** Mostra o caminho calculado apenas integrando os movimentos relativos quadro a quadro (`odometria.py`). Nos primeiros trechos retilíneos, a linha azul acompanha bem a referência preta; contudo, a cada curva realizada pelo veículo, pequenos erros residuais de rotação ($\Delta \theta$) e escala se acumulam. Esse fenômeno, conhecido como ***drift***, faz com que a trajetória azul termine deslocada em relação ao ponto real de chegada (círculo azul distante da estrela preta), falhando em fechar o circuito.
  3. **Linha Verde (*Com Loop Closure* / SLAM Otimizado):** Representa a trajetória após a detecção da revisita (`loop_closure.py`) e a otimização global do grafo de poses (`pose_graph.py`). Ao reconhecer que o veículo retornou ao ponto de partida no final do trajeto, o otimizador distribui o erro acumulado ao longo de todos os vértices anteriores, "puxando" a curva de volta e fazendo com que o ponto final estimado (quadrado verde) coincida com o ponto real de chegada (estrela preta).

### 2. `evidencia_loop_closure.png` (Validação Visual de Fechamento de Ciclo)

Esta imagem serve como prova auditável de que a correção observada na linha verde do gráfico anterior não foi artificial, mas sim fundamentada em correspondências visuais reais extraídas das imagens da câmera.

* **Composição da Imagem:** Exibe lado a lado dois quadros separados por centenas de instantes no tempo (por exemplo, o **Frame 0** no início da gravação e um quadro próximo ao final do percurso, como o **Frame 715+**), no momento em que o veículo retorna à mesma rua/cruzamento inicial.
* **Significado das Linhas Verdes:** Cada linha verde conecta um ponto de interesse (*keypoint*) detectado na imagem inicial ao seu respectivo par geometricamente validado (*inlier* após RANSAC) na imagem atual.
* **Interpretação Técnica:** As ligações ancoram-se em elementos estáticos e distintivos da cena urbana — como quinas de muros, troncos e copas de árvores, postes e sinalizações horizontais da pista. A alta densidade de linhas paralelas e geometricamente coerentes confirma que o algoritmo rejeitou objetos dinâmicos e falso-positivos, fornecendo uma restrição rígida confiável para o fechamento do grafo.

### 3. `mapa_3d_sem_loop.ply` vs. `mapa_3d_com_loop.ply` (Reconstrução 3D)

Ambos os arquivos estão no formato padrão **PLY (*Polygon File Format*)** em codificação ASCII, armazenando as nuvens de pontos tridimensionais trianguladas durante o trajeto (cada vértice contém coordenadas espaciais `x y z` e atributos de cor `red green blue`).

* **`mapa_3d_sem_loop.ply` (Mapa com Distorção Global):**
  * Construído projetando os pontos 3D locais utilizando as poses brutas da odometria (linha azul).
  * **Efeito Visual:** Embora locais individuais pareçam nítidos, ao inspecionar a região onde o veículo completa a volta (início e fim do circuito), nota-se um **efeito de duplicação ("fantasma")**: a mesma rua, os mesmos muros e as mesmas árvores aparecem desenhados duas vezes com um deslocamento lateral/angular entre si, refletindo diretamente o *drift* acumulado.

* **`mapa_3d_com_loop.ply` (Mapa Globalmente Consistente):**
  * Construído reprojetando os mesmos pontos 3D utilizando as poses corrigidas pelo otimizador (`pose_graph.py`, linha verde).
  * **Efeito Visual:** As estruturas da região inicial e final do circuito sobrepõem-se perfeitamente em um único modelo geométrico coeso. As paredes, esquinas e o traçado da via alinham-se sem duplicações, demonstrando a consistência espacial alcançada pelo SLAM.

### 4. `mapa_3d_interativo.html` (Inspeção Interativa via Navegador)

Arquivo autocontido gerado (via biblioteca `Plotly`) para permitir a exploração tridimensional do resultado sem exigir a instalação de softwares externos de CAD ou processamento de nuvens de pontos.

* **Funcionalidades:** Ao abrir o arquivo em qualquer navegador web (Chrome, Firefox, Edge), o usuário pode rotacionar livremente a cena em 360°, aplicar zoom em trechos específicos da via, alternar a visibilidade entre as camadas (Trajetória *Ground Truth*, Odometria, SLAM Otimizado e Nuvem de Pontos) e inspecionar as coordenadas exatas $(X, Y, Z)$ de qualquer ponto ao passar o cursor do mouse.

## 🛠️ Como Visualizar os Arquivos `.ply` Localmente

Além da versão web em `mapa_3d_interativo.html`, os arquivos `.ply` podem ser inspecionados nativamente usando o script dedicado na raiz do projeto:

```bash
python visualizador_3d.py
```

Alternativamente, podem ser abertos em softwares especializados de código aberto como **CloudCompare**, **MeshLab** ou **Blender**.