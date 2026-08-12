# vision_geometry

Projeção **pixel → mundo** para detecções da câmera de baixo do drone.

Biblioteca de cabeçalho apenas (header-only). Depende de OpenCV e Eigen, e de
mais nada — **em particular, não depende de ROS**.

## Por que sem ROS

Em 2025 esta matemática vivia dentro de um nó ROS (`fase1/include/fase1/vision_fase1.hpp`,
493 linhas, replicada em fase2, fase3 e fase4). A consequência prática não foi
o acoplamento em si: foi que **nunca houve como testá-la**. Conferir um resultado
exigia subir Gazebo, voar até uma base e julgar a olho se o número parecia certo.

Erro de sinal em referencial não parece errado a olho. Ele parece um controle
mal sintonizado.

Separada, cada caso vira aritmética conferível na mão: pixel conhecido + pose
conhecida → posição esperada. Os 15 testes em `test/` rodam em milissegundos,
sem grafo ROS, e já pegaram dois erros reais (documentados abaixo).

## Convenção de referenciais

Isto é a fonte de erro silencioso número um. Está fixado aqui e é o contrato:

| Referencial | Eixos |
|---|---|
| **Mundo (FRD)** | x frente, y direita, **z para BAIXO**. Drone a 5 m tem `z = -5`; o solo é `z = 0`. |
| **Corpo (FRD)** | x frente do drone, y direita, z baixo |
| **Câmera (OpenCV)** | x direita da imagem, y **baixo** da imagem, z ao longo do eixo óptico |

Os extrínsecos são a **pose da câmera no corpo**: `R_b_c = Rz(yaw)·Ry(pitch)·Rx(roll)`
leva vetores da câmera para o corpo.

### A montagem real (e por que o yaw é π/2)

Câmera olhando para baixo com o topo da imagem apontando para a frente do drone:

```
imagem +x  →  corpo +Y (direita)
imagem +y  →  corpo -X (trás)
eixo óptico +Z_cam  →  corpo +Z (baixo)
```

Isso é `roll=0, pitch=0, yaw=π/2`. O yaw não é π/2 porque a câmera esteja
fisicamente girada: é porque as convenções de imagem (x direita, y baixo) e de
corpo (x frente, y direita) já diferem de 90°, e o extrínseco absorve isso.

> **Cuidado.** Extrínsecos **nulos** também dão uma câmera olhando para baixo —
> o eixo óptico cai em +Z do corpo do mesmo jeito. O que muda é o giro em torno
> dele: com zeros, a direita da imagem vira a **frente** do drone. Os dois
> "olham para baixo"; um deles mede as coisas 90° fora de lugar, sem erro nenhum.
> Por isso há duas fixtures nos testes (`alignedCamera` e `verticalCamera`), e
> por isso os testes de mapeamento de eixo usam a segunda.

Os configs de 2025 discordavam entre si sobre isto — `fase1/fsm.yaml` usava
`yaw=π/2` (correto e documentado), enquanto `fase2` e `fase4` traziam
`pitch=π/2` num arquivo (que aponta o eixo óptico para a **frente**, apesar do
comentário dizer "90° pitch down") e zeros em outro. Três montagens para a mesma
câmera no mesmo drone. Esta biblioteca segue a da fase 1.

## API

```cpp
#include "vision_geometry/ground_projector.hpp"
using namespace vision_geometry;

CameraCalibration calib;                       // fx/fy/cx/cy, extrínsecos, distorção
// ou, se você só tem o FOV do SDF do Gazebo:
auto calib = CameraCalibration::fromHorizontalFov(1.047, 640, 480);

GroundProjector proj(calib);

DronePose pose;                                // position (FRD) + rpy
BoundingBox bbox;                              // centro, tamanho, rotação

// (a) altura do alvo conhecida — barato e robusto
Eigen::Vector3d p = proj.projectToPlane(pose, bbox, /*plane_z=*/ -0.75);

// (b) alvo é um quadrado de tamanho conhecido — recupera a altura sozinho
Eigen::Vector3d p = proj.projectBySquarePnP(pose, bbox, /*fallback_plane_z=*/ -0.75);
```

`projectBySquarePnP` degrada em cascata: `IPPE_SQUARE` → `ITERATIVE` →
`projectToPlane`. Caixa degenerada (< 2 px) cai direto no plano.

### Casos degenerados cobertos

| Situação | Comportamento |
|---|---|
| Raio quase paralelo ao plano | devolve a projeção da origem da câmera no plano, não NaN |
| Interseção atrás da câmera | idem — nunca devolve ponto atrás |
| Bbox menor que 2 px | pula o PnP, usa o plano |
| Intrínsecos inválidos | `fromHorizontalFov` rejeita na construção |

## A armadilha do `SOLVEPNP_IPPE_SQUARE`

Medido nesta máquina, OpenCV 4.11:

```
objeto Y-baixo + ITERATIVE     ok=1  tvec=(0, 0, 5)   correto
objeto Y-baixo + IPPE_SQUARE   ok=1  tvec=(0, 0, 0)   ERRADO
objeto Y-cima  + IPPE_SQUARE   ok=1  tvec=(0, 0, 5)   correto
```

O `IPPE_SQUARE` exige os pontos do objeto numa ordem específica, com **+Y para
cima**. Com a ordem Y-para-baixo — que é a intuitiva, já que a imagem tem y
crescendo para baixo — ele **retorna sucesso e translação zero**: nenhuma
exceção, nenhum aviso, só a afirmação de que o alvo está exatamente no centro
óptico da câmera.

O código de 2025 usava a ordem Y-baixo, mas guardava a chamada com
`#ifdef cv_SOLVEPNP_IPPE_SQUARE` — macro que não existe, escrita em minúsculas.
O guard nunca era verdadeiro, então ele sempre caía no `ITERATIVE` e funcionava
**por acidente**. Quem "consertasse" aquele `#ifdef` teria quebrado a estimativa
de posição sem nenhuma mensagem de erro.

Aqui a ordem correta está fixada e os testes `ProjectBySquarePnP.*` a travam:
com a ordem errada eles falham devolvendo a própria posição do drone.

## Testes

```bash
colcon build --packages-select vision_geometry
colcon test --packages-select vision_geometry
colcon test-result --verbose
```

Os testes bloqueiam o CI nos dois distros (Humble e Jazzy). Aqui isso não é
zelo: a biblioteca não tem simulação que a exercite, então o teste unitário é a
**única** barreira antes de um erro de sinal chegar ao voo.
