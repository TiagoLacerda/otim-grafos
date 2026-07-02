# Variações do A*

Implementação e comparação de variantes do A* em mapas de grade.

## Requisitos e compilação

Requer GNU Make, g++ e raylib instalada em `C:/raylib/raylib/src`. A gravação
das animações também requer `ffmpeg` disponível no `PATH`.

```powershell
make build benchmark_mapper benchmark_runner benchmark_reader
```

Para compilar e executar os testes:

```powershell
make tests
.\tests.exe
```

## Ferramentas

### Visualizador interativo

```powershell
.\main.exe assets\datasets\bg512-map\AR0011SR.map
```

Recebe um mapa no formato Moving AI. Use `W` para desenhar obstáculos, `X` para
apagar, `S`/`E` para posicionar origem/destino, o botão do meio para mover a
câmera e a roda do mouse para alterar a ampliação. Use as setas esquerda e
direita para alternar o algoritmo exibido; o caminho aparece em células sólidas
e a área expandida desaparece gradualmente. A seleção inclui Dijkstra, A*
clássico e as cinco variantes estudadas. Com A* selecionado, use as setas para
cima e para baixo para alternar entre as heurísticas Manhattan, Euclidiana e
Octile. Manhattan usa vizinhança de 4 conexões; Euclidiana e Octile usam 8, e
Dijkstra usa 4. Pressione `R` para reiniciar e gravar a expansão selecionada em
um MP4 com as dimensões exatas do mapa; os vídeos são salvos em `recordings/`.
Durante a expansão, o caminho aparece sem suavização e é substituído pela versão
suavizada quando a busca termina.

### Seleção dos pares do teste de desempenho

```powershell
.\benchmark_mapper.exe assets\datasets\bg512-map
```

Recebe a pasta com os mapas e acrescenta os pares selecionados a
`assets/benchmark_points.csv`. Os controles são exibidos na própria janela.

### Execução do teste de desempenho

```powershell
.\benchmark_runner.exe assets\benchmark_points.csv
```

Recebe o CSV de pares, carrega os mapas de `assets/datasets/bg512-map` e
sobrescreve `assets/benchmark_results.csv` com os resultados.

### Leitura dos resultados

```powershell
.\benchmark_reader.exe assets\benchmark_results.csv
```

Leia primeiro `found` (caminhos encontrados): resultados de algoritmos com taxas
de sucesso diferentes não são diretamente equivalentes. Nas comparações com o
A* clássico, razões menores que 1 indicam melhora; em `turns +/-` (diferença no
número de curvas), valores negativos são melhores. As tabelas de vitórias contam
em quantos pares cada métrica melhorou.
