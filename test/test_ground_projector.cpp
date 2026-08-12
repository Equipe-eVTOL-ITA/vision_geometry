// Testes da projeção pixel → mundo.
//
// A versão de 2025 desta matemática vivia dentro de um nó ROS e por isso nunca
// teve teste: conferir um resultado exigia simulação de pé e olho humano. Aqui
// os casos são construídos de forma que a resposta certa seja calculável à mão.
//
// Convenção em uso, repetida porque é a fonte de erro de sinal: mundo FRD, z
// para BAIXO. Drone a 5 m de altura tem z = -5; o solo tem z = 0.

#include <cmath>
#include <tuple>
#include <vector>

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

TEST(ProjectBySquarePnP, RecuperaAAlturaDoAlvoDentroDaTolerancia)
{
  CameraCalibration c = alignedCamera();
  c.target_size = 1.0;
  c.pnp_max_plane_deviation = 1.5;
  GroundProjector proj(c);

  // Uma base de 1 m de altura sobre o solo: o alvo está em z = -1, enquanto o
  // palpite de plano informado é o próprio solo, z = 0. É EXATAMENTE para isto
  // que o PnP existe — descobrir a altura da base sem que ninguém a informe.
  //
  // A 4 m de distância do drone, o alvo de 1 m ocupa 400*1/4 = 100 px.
  BoundingBox b = centered(100.0 / 800.0);

  const auto p = proj.projectBySquarePnP(hovering(5.0), b, 0.0);

  EXPECT_NEAR(p.z(), -1.0, 1e-1) << "deve achar o topo da base, nao o palpite";
  EXPECT_GT(std::abs(p.z()), 0.1) << "se tivesse caido no plano, z seria 0";
}

// NOTA SOBRE O TESTE ACIMA, que já existiu com outra premissa.
//
// A versão original punha o alvo a 3 m do plano informado e exigia que o PnP
// ignorasse o palpite por completo. Essa premissa não se sustenta neste
// domínio: uma base de pouso tem altura conhecida e limitada — no perfil da
// fase 1, `max_base_height` é 1,5 m — e um resultado a 3 m do plano não é uma
// base, é erro de escala.
//
// Foi um alvo assim, a 10 m ABAIXO do solo, que tirou o drone da arena em SITL.
// O PnP sem limite não é mais informativo: é apenas menos protegido. A
// tolerância virou parâmetro (`pnp_max_plane_deviation`) justamente para que
// cada missão declare o quanto conhece do seu alvo.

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

// --- Guardas contra escala errada no PnP -------------------------------------
//
// Todos os casos abaixo vêm de um voo real em SITL, em que a missão perseguiu
// uma base fantasma para fora da arena. Os números são os medidos.

TEST(ProjectBySquarePnP, CaixaRecortadaNaBordaNaoViraAlvoDistante)
{
  CameraCalibration c = verticalCamera();
  c.target_size = 1.0;
  GroundProjector proj(c);

  DronePose pose = hovering(2.36);

  // Base saindo pela direita do quadro: o detector recorta a caixa na borda e
  // o que sobra tem 63 px de lado, contra os ~300 px que ela tinha inteira.
  // O PnP, sozinho, conclui que o alvo está a 6,6 m e 10 m ABAIXO do solo.
  BoundingBox recortada;
  recortada.center_x = 0.959;
  recortada.center_y = 0.527;
  recortada.width = 0.0488;
  recortada.height = 0.0788;
  recortada.rotation = 0.0;

  const auto p = proj.projectBySquarePnP(pose, recortada, 0.0);

  // NOTA sobre QUAL guarda pega este caso.
  //
  // Esta caixa NÃO encosta na borda pelo teste geométrico: o centro está a
  // 33 px da margem direita e a semi-extensão é de 20 px. O que aconteceu no
  // voo não foi recorte na borda — foi a segmentação HSV perdendo parte da
  // base conforme ela ia para a periferia do quadro. A largura desabou de
  // 244 px para 39 px com o centro ainda dentro da imagem.
  //
  // Quem rejeita o resultado, portanto, é a guarda do PLANO, e não a da borda.
  // As duas cobrem o mesmo sintoma — o PnP errando a escala — por caminhos
  // independentes, e é por isso que vale ter as duas.
  EXPECT_FALSE(proj.touchesBorder(recortada))
    << "o centro esta dentro da imagem; nao e recorte de borda";

  // Sem a guarda, isto daria z ≈ +10 m: dez metros abaixo do chão.
  EXPECT_NEAR(p.z(), 0.0, 1e-9) << "deve cair na projecao por plano";

  // E o ponto tem de caber no campo de visao. A 2,36 m com FOV de 60 graus, o
  // ponto mais distante visivel esta a ~1,9 m do nadir.
  const double distancia = (p.head<2>() - pose.position.head<2>()).norm();
  EXPECT_LT(distancia, 2.5) << "distancia geometricamente impossivel: " << distancia;
}

TEST(ProjectBySquarePnP, ResultadoLongeDoPlanoEhDescartado)
{
  CameraCalibration c = verticalCamera();
  c.target_size = 1.0;
  c.pnp_max_plane_deviation = 1.5;
  GroundProjector proj(c);

  // Caixa BEM DENTRO do quadro, mas pequena demais para a altura: simula um
  // alvo cujo tamanho real não é o configurado. O PnP acha que está longe.
  BoundingBox pequena = centered(20.0 / 800.0);
  const auto p = proj.projectBySquarePnP(hovering(2.5), pequena, 0.0);

  EXPECT_FALSE(proj.touchesBorder(pequena)) << "esta no centro, nao na borda";
  EXPECT_NEAR(p.z(), 0.0, 1e-9) << "fora do plano, logo descartado";
}

TEST(ProjectBySquarePnP, CaixaBoaNoMeioContinuaUsandoPnP)
{
  CameraCalibration c = verticalCamera();
  c.target_size = 1.0;
  GroundProjector proj(c);

  // A guarda não pode estragar o caso normal: alvo de 1 m visto de 2,5 m ocupa
  // 400*1/2.5 = 277 px com fx=400... aqui fx=400, entao 160 px.
  // O PnP deve recuperar a altura sozinho, sem cair no plano.
  BoundingBox boa = centered(160.0 / 800.0);
  const auto p = proj.projectBySquarePnP(hovering(2.5), boa, /*palpite errado=*/ -1.0);

  EXPECT_FALSE(proj.touchesBorder(boa));
  // Se tivesse caido no plano, z seria exatamente -1.0 (o palpite).
  EXPECT_NEAR(p.z(), 0.0, 0.2) << "deve recuperar o solo pelo PnP, nao usar o palpite";
}

TEST(ProjectBySquarePnP, TouchesBorderReconheceOsQuatroLados)
{
  GroundProjector proj(verticalCamera());

  BoundingBox b = centered(0.1);
  EXPECT_FALSE(proj.touchesBorder(b));

  for (const auto & [cx, cy, lado] : std::vector<std::tuple<double, double, const char *>>{
        {0.02, 0.5, "esquerda"}, {0.98, 0.5, "direita"},
        {0.5, 0.02, "topo"}, {0.5, 0.98, "base"}}) {
    BoundingBox na_borda = centered(0.1);
    na_borda.center_x = cx;
    na_borda.center_y = cy;
    EXPECT_TRUE(proj.touchesBorder(na_borda)) << "nao detectou a borda " << lado;
  }
}

TEST(ProjectBySquarePnP, CaixaQueRealmenteAlcancaABordaEhRejeitada)
{
  CameraCalibration c = verticalCamera();
  c.target_size = 1.0;
  GroundProjector proj(c);

  // Recorte de verdade: a caixa tem 300 px de lado e o centro a 140 px da
  // margem esquerda, então a extensão ultrapassa a borda. O tamanho reportado
  // é o do pedaço visível, menor que o do alvo — e o PnP leria isso como
  // distância maior.
  BoundingBox na_borda;
  na_borda.center_x = 140.0 / 800.0;
  na_borda.center_y = 0.5;
  na_borda.width = 300.0 / 800.0;
  na_borda.height = 300.0 / 800.0;
  na_borda.rotation = 0.0;

  EXPECT_TRUE(proj.touchesBorder(na_borda));

  const auto p = proj.projectBySquarePnP(hovering(2.5), na_borda, 0.0);
  EXPECT_NEAR(p.z(), 0.0, 1e-9) << "caixa recortada nao pode usar PnP";
}

TEST(ProjectBySquarePnP, CaixaGrandeECentradaAindaUsaPnP)
{
  CameraCalibration c = verticalCamera();
  c.target_size = 1.0;
  GroundProjector proj(c);

  // A guarda de borda não pode desligar o PnP justamente quando o alvo aparece
  // grande — que é quando ele é mais confiável. Uma caixa de 300 px centrada
  // numa imagem de 800 sobra 250 px de folga de cada lado.
  //
  // Com o teste antigo, que usava o raio do circulo circunscrito (212 px), o
  // centro precisaria estar entre 214 e 586: esta caixa passaria, mas uma de
  // 400 px ja seria rejeitada em quase todo o quadro.
  BoundingBox grande = centered(300.0 / 800.0);
  EXPECT_FALSE(proj.touchesBorder(grande));

  // 300 px de um alvo de 1 m com fx=400 => distancia 400/300 = 1.33 m.
  // Drone a 2.5 m => alvo em z = -2.5 + 1.33 = -1.17, dentro da tolerancia.
  const auto p = proj.projectBySquarePnP(hovering(2.5), grande, 0.0);
  EXPECT_NEAR(p.z(), -1.17, 0.1) << "deve usar o PnP, nao cair no plano";
}
