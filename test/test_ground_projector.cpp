// Testes da projeção pixel → mundo.
//
// A versão de 2025 desta matemática vivia dentro de um nó ROS e por isso nunca
// teve teste: conferir um resultado exigia simulação de pé e olho humano. Aqui
// os casos são construídos de forma que a resposta certa seja calculável à mão.
//
// Convenção em uso, repetida porque é a fonte de erro de sinal: mundo FRD, z
// para BAIXO. Drone a 5 m de altura tem z = -5; o solo tem z = 0.

#include <cmath>

#include <gtest/gtest.h>

#include "vision_geometry/ground_projector.hpp"

using vision_geometry::BoundingBox;
using vision_geometry::CameraCalibration;
using vision_geometry::DronePose;
using vision_geometry::GroundProjector;

namespace
{

/// Câmera apontando para baixo com os eixos ALINHADOS ao corpo (extrínsecos
/// nulos). Com 800x800 e fx = fy = 400 o campo de visão é exatamente 90°, o que
/// torna as contas fechadas.
///
/// Atenção ao que "alinhado" implica: o eixo x da CÂMERA é a direita da imagem,
/// e o eixo x do CORPO é a frente do drone. Alinhar os dois significa que a
/// direita da imagem aponta para a FRENTE do drone — uma câmera montada girada
/// 90°. É o caso mais simples de conferir na mão, e por isso serve de base,
/// mas não é como a câmera fica montada de verdade.
CameraCalibration alignedCamera()
{
  CameraCalibration c;
  c.fx = 400.0;
  c.fy = 400.0;
  c.cx = 400.0;
  c.cy = 400.0;
  c.image_width = 800;
  c.image_height = 800;
  c.bbox_is_normalized = true;
  c.roll = 0.0;
  c.pitch = 0.0;
  c.yaw = 0.0;
  c.tx = 0.0;
  c.ty = 0.0;
  c.tz = 0.0;
  c.target_size = 1.0;
  return c;
}

/// A montagem que o time de fato usa. Não é inferência: é o que está em
/// `cbr_2025/fase1/config/fsm.yaml`, que declara `camera_yaw: 1.570796327` com
/// o mapeamento escrito ao lado —
///
///     imagem +x  →  corpo +Y (direita)
///     imagem +y  →  corpo -X (trás)
///     eixo óptico +Z_cam  →  corpo +Z (baixo)
///
/// ou seja, o topo da imagem é a frente do drone. Uma rotação de +90° em torno
/// de z leva os eixos da câmera nesses do corpo, e é por isso que o yaw é pi/2
/// mesmo a câmera não estando "girada" no sentido intuitivo: o giro compensa a
/// diferença entre a convenção da imagem (x direita, y baixo) e a do corpo
/// (x frente, y direita).
CameraCalibration verticalCamera()
{
  CameraCalibration c = alignedCamera();
  c.yaw = M_PI / 2.0;
  return c;
}

DronePose hovering(double altitude_m, double yaw_rad = 0.0)
{
  DronePose p;
  // z para baixo: 5 m de altura é z = -5.
  p.position = Eigen::Vector3d(0.0, 0.0, -altitude_m);
  p.rpy = Eigen::Vector3d(0.0, 0.0, yaw_rad);
  return p;
}

BoundingBox centered(double size = 0.1)
{
  BoundingBox b;
  b.center_x = 0.5;
  b.center_y = 0.5;
  b.width = size;
  b.height = size;
  b.rotation = 0.0;
  return b;
}

}  // namespace

// --- projectToPlane ---------------------------------------------------------

TEST(ProjectToPlane, CentroDaImagemCaiEmbaixoDoDrone)
{
  GroundProjector proj(alignedCamera());
  const auto p = proj.projectToPlane(hovering(5.0), centered(), 0.0);

  EXPECT_NEAR(p.x(), 0.0, 1e-9);
  EXPECT_NEAR(p.y(), 0.0, 1e-9);
  EXPECT_NEAR(p.z(), 0.0, 1e-9);
}

TEST(ProjectToPlane, DeslocamentoLateralEscalaComAAltura)
{
  GroundProjector proj(verticalCamera());

  // Um quarto da largura à direita do centro = 200 px. Com fx = 400, a
  // tangente do ângulo é 200/400 = 0.5, então a 5 m de altura o ponto no chão
  // está a 2.5 m à direita.
  BoundingBox b = centered();
  b.center_x = 0.75;

  const auto p = proj.projectToPlane(hovering(5.0), b, 0.0);
  EXPECT_NEAR(p.x(), 0.0, 1e-6);
  EXPECT_NEAR(p.y(), 2.5, 1e-6);

  // Ao dobrar a altura, o mesmo pixel aponta para o dobro da distância.
  const auto p10 = proj.projectToPlane(hovering(10.0), b, 0.0);
  EXPECT_NEAR(p10.y(), 5.0, 1e-6);
}

TEST(ProjectToPlane, PixelParaCimaNaImagemEhParaFrenteNoMundo)
{
  GroundProjector proj(verticalCamera());

  // y da imagem cresce para baixo; o topo da imagem é a frente do drone.
  BoundingBox b = centered();
  b.center_y = 0.25;

  const auto p = proj.projectToPlane(hovering(5.0), b, 0.0);
  EXPECT_GT(p.x(), 0.0) << "o topo da imagem deve mapear para +x (frente)";
  EXPECT_NEAR(p.y(), 0.0, 1e-6);
  EXPECT_NEAR(p.x(), 2.5, 1e-6);
}

TEST(ProjectToPlane, GuinadaGiraOPontoEmTornoDoDrone)
{
  GroundProjector proj(verticalCamera());

  BoundingBox b = centered();
  b.center_y = 0.25;  // 2.5 m à frente quando yaw = 0

  // Com guinada de +90° (horária vista de cima, pois z aponta para baixo),
  // o que estava à frente passa a estar à direita.
  const auto p = proj.projectToPlane(hovering(5.0, M_PI / 2.0), b, 0.0);
  EXPECT_NEAR(p.x(), 0.0, 1e-6);
  EXPECT_NEAR(p.y(), 2.5, 1e-6);
}

TEST(ProjectToPlane, PlanoMaisAltoDaPontoMaisProximo)
{
  GroundProjector proj(verticalCamera());
  BoundingBox b = centered();
  b.center_x = 0.75;

  // Uma base de 1 m de espessura: o plano está em z = -1, não em 0.
  const auto no_chao = proj.projectToPlane(hovering(5.0), b, 0.0);
  const auto na_base = proj.projectToPlane(hovering(5.0), b, -1.0);

  EXPECT_NEAR(no_chao.y(), 2.5, 1e-6);
  EXPECT_NEAR(na_base.y(), 2.0, 1e-6) << "4 m de queda em vez de 5 m";
  EXPECT_NEAR(na_base.z(), -1.0, 1e-9);
}

TEST(ProjectToPlane, ExtrinsecoDeslocaAOrigemDaCamera)
{
  CameraCalibration c = alignedCamera();
  c.tx = 0.10;   // câmera 10 cm à frente do centro do drone
  c.tz = 0.05;   // e 5 cm abaixo
  GroundProjector proj(c);

  const auto p = proj.projectToPlane(hovering(5.0), centered(), 0.0);

  // Olhando reto para baixo a partir de uma câmera adiantada, o ponto no chão
  // também fica adiantado do mesmo tanto.
  EXPECT_NEAR(p.x(), 0.10, 1e-6);
  EXPECT_NEAR(p.y(), 0.0, 1e-9);
}

TEST(ProjectToPlane, RaioAtrasDoPlanoNaoExplode)
{
  GroundProjector proj(alignedCamera());

  // Drone ABAIXO do plano pedido: a interseção fica atrás da câmera. Não deve
  // travar nem devolver NaN — deve degradar para um ponto no plano.
  DronePose p = hovering(5.0);
  const auto out = proj.projectToPlane(p, centered(), -10.0);

  EXPECT_TRUE(std::isfinite(out.x()));
  EXPECT_TRUE(std::isfinite(out.y()));
  EXPECT_NEAR(out.z(), -10.0, 1e-9);
}

// --- projectBySquarePnP -----------------------------------------------------

TEST(ProjectBySquarePnP, QuadradoCentradoDaAAlturaCerta)
{
  CameraCalibration c = alignedCamera();
  c.target_size = 1.0;
  GroundProjector proj(c);

  // Um quadrado de 1 m visto de 5 m com fx = 400 ocupa 400*1/5 = 80 px,
  // ou seja 0.1 em coordenada normalizada de 800 px.
  BoundingBox b = centered(80.0 / 800.0);

  const auto p = proj.projectBySquarePnP(hovering(5.0), b, 0.0);

  EXPECT_NEAR(p.x(), 0.0, 1e-3);
  EXPECT_NEAR(p.y(), 0.0, 1e-3);
  EXPECT_NEAR(p.z(), 0.0, 5e-2) << "deve recuperar o solo sem lhe ser informado";
}

TEST(ProjectBySquarePnP, NaoPrecisaSuporAAlturaDoAlvo)
{
  CameraCalibration c = alignedCamera();
  c.target_size = 1.0;
  GroundProjector proj(c);

  // Mesmo alvo, agora a 2 m do drone: ocupa 400*1/2 = 200 px.
  BoundingBox b = centered(200.0 / 800.0);

  // O palpite de plano dado é deliberadamente errado (0.0, ou seja 5 m abaixo).
  const auto p = proj.projectBySquarePnP(hovering(5.0), b, 0.0);

  // O PnP deve achar 2 m abaixo do drone, isto é z = -3, e ignorar o palpite.
  EXPECT_NEAR(p.z(), -3.0, 1e-1);
}

TEST(ProjectBySquarePnP, CaixaDegeneradaCaiNoPlano)
{
  GroundProjector proj(alignedCamera());

  BoundingBox b = centered();
  b.width = 1.0 / 800.0;    // 1 px
  b.height = 1.0 / 800.0;

  const auto pnp = proj.projectBySquarePnP(hovering(5.0), b, 0.0);
  const auto plano = proj.projectToPlane(hovering(5.0), b, 0.0);

  EXPECT_NEAR(pnp.x(), plano.x(), 1e-9);
  EXPECT_NEAR(pnp.y(), plano.y(), 1e-9);
  EXPECT_NEAR(pnp.z(), plano.z(), 1e-9) << "caixa de 1 px deve usar o fallback";
}

// --- lockToPlane ------------------------------------------------------------

TEST(LockToPlane, RebaixaMantendoADirecao)
{
  GroundProjector proj(alignedCamera());
  const DronePose pose = hovering(5.0);

  // Ponto a 2 m abaixo do drone e 1 m à direita.
  const Eigen::Vector3d ponto(0.0, 1.0, -3.0);
  const auto travado = proj.lockToPlane(pose, ponto, 0.0);

  EXPECT_NEAR(travado.z(), 0.0, 1e-9);
  // A 5 m em vez de 2 m, o mesmo ângulo dá 2.5 m de deslocamento.
  EXPECT_NEAR(travado.y(), 2.5, 1e-6);
}

// --- calibração -------------------------------------------------------------

TEST(Calibracao, FovConstroiIntrinsecosCoerentes)
{
  // 90° de FOV horizontal numa imagem já quadrada de 800: fx deve dar 400.
  const auto c = CameraCalibration::fromHorizontalFov(M_PI / 2.0, 800, 800, 800);

  EXPECT_NEAR(c.fx, 400.0, 1e-6);
  EXPECT_NEAR(c.fy, 400.0, 1e-6);
  EXPECT_NEAR(c.cx, 400.0, 1e-6);
  EXPECT_NEAR(c.cy, 400.0, 1e-6);
}

TEST(Calibracao, FovConsideraORecorteCentral)
{
  // Sensor 1920x1080 recortado para 1080x1080 e reduzido para 800.
  const auto c = CameraCalibration::fromHorizontalFov(M_PI / 2.0, 1920, 1080, 800);

  const double f_orig = 1920.0 / (2.0 * std::tan(M_PI / 4.0));  // = 960
  const double escala = 800.0 / 1080.0;

  EXPECT_NEAR(c.fx, f_orig * escala, 1e-6);
  // O ponto principal fica no centro do recorte.
  EXPECT_NEAR(c.cx, 400.0, 1e-6);
  EXPECT_NEAR(c.cy, 400.0, 1e-6);
}

TEST(Calibracao, ParametrosInvalidosSaoRejeitados)
{
  CameraCalibration c = alignedCamera();
  c.fx = 0.0;
  EXPECT_THROW(GroundProjector{c}, std::invalid_argument);

  EXPECT_THROW(
    CameraCalibration::fromHorizontalFov(0.0, 800, 800, 800), std::invalid_argument);
}

TEST(Calibracao, CaixaEmPixelsEquivaleANormalizada)
{
  CameraCalibration norm = alignedCamera();
  CameraCalibration px = alignedCamera();
  px.bbox_is_normalized = false;

  BoundingBox b_norm = centered();
  b_norm.center_x = 0.75;

  BoundingBox b_px = b_norm;
  b_px.center_x = 0.75 * 800.0;
  b_px.center_y = 0.5 * 800.0;
  b_px.width = b_norm.width * 800.0;
  b_px.height = b_norm.height * 800.0;

  const auto a = GroundProjector(norm).projectToPlane(hovering(5.0), b_norm, 0.0);
  const auto c = GroundProjector(px).projectToPlane(hovering(5.0), b_px, 0.0);

  EXPECT_NEAR(a.x(), c.x(), 1e-9);
  EXPECT_NEAR(a.y(), c.y(), 1e-9);
}
