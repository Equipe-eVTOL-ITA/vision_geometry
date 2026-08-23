// =============================================================================
// vision_geometry — projeção pixel → mundo
// =============================================================================
//
// Dada uma caixa delimitadora vinda de um detector e a pose do drone, devolve
// onde aquilo está no mundo. Duas estratégias, da mais barata para a mais
// precisa:
//
//   projectToPlane()     lança o raio do pixel e cruza com um plano horizontal
//                        de altura conhecida. Precisa só saber a altura do
//                        chão. Erra quando o alvo não está no plano suposto.
//
//   projectBySquarePnP() trata a caixa girada como um quadrado de lado
//                        conhecido e resolve a pose por PnP. Não depende de
//                        supor altura, mas exige que o alvo seja mesmo um
//                        quadrado plano e que a caixa esteja bem ajustada.
//                        Cai de volta no plano quando a caixa é degenerada ou
//                        o PnP não converge.
//
// POR QUE ISTO NÃO DEPENDE DE ROS
// -------------------------------
// A versão de 2025 vivia dentro de um rclcpp::Node, misturada com a assinatura
// do tópico de detecções e com a publicação de telemetria. O efeito colateral é
// que a matemática nunca pôde ser testada: exigia um grafo ROS de pé, um drone
// voando e alguém olhando para a tela.
//
// Aqui a entrada é uma struct e a saída é um vetor. Dá para alimentar um pixel
// conhecido com uma pose conhecida e conferir o resultado contra a conta feita
// à mão — que é o que test/test_ground_projector.cpp faz. A cola com ROS mora
// na missão, onde ela pertence.
//
// CONVENÇÃO DE EIXOS
// ------------------
// Mundo e corpo em FRD: x para frente, y para a direita, z para BAIXO. Portanto
// z positivo significa abaixo da origem, e o solo tem z > 0 se a origem está no
// ar. Guinada positiva é horária vista de cima.
//
// Câmera na convenção do OpenCV: z para frente no eixo óptico, x para a direita
// na imagem, y para baixo na imagem.
//
// Os extrínsecos são a POSE DA CÂMERA EXPRESSA NO CORPO: a rotação leva vetores
// da câmera para o corpo, e a translação é a origem da câmera escrita em
// coordenadas do corpo. Em FRD, tz positivo quer dizer câmera ABAIXO do centro
// do drone — que é o caso da câmera vertical.
//
// Trocar qualquer uma dessas convenções sem trocar a conta produz erro de
// sinal, e erro de sinal aqui não aparece como exceção: aparece como o drone
// pousando no lugar errado.
// =============================================================================

#ifndef VISION_GEOMETRY__GROUND_PROJECTOR_HPP_
#define VISION_GEOMETRY__GROUND_PROJECTOR_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

namespace vision_geometry
{

/// Caixa delimitadora girada, como sai de um detector.
struct BoundingBox
{
  /// Centro. Normalizado em [0,1] ou em pixels, conforme
  /// CameraCalibration::bbox_is_normalized.
  double center_x{0.0};
  double center_y{0.0};
  /// Lados, na mesma unidade do centro.
  double width{0.0};
  double height{0.0};
  /// Rotação em radianos, anti-horária no referencial da imagem.
  double rotation{0.0};
};

/// Pose do drone no mundo.
struct DronePose
{
  /// Posição em mundo FRD (metros).
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  /// roll, pitch, yaw em radianos, em torno dos eixos do corpo.
  Eigen::Vector3d rpy{Eigen::Vector3d::Zero()};
};

/// Intrínsecos, distorção e extrínsecos da câmera.
///
/// Os intrínsecos devem descrever a IMAGEM PUBLICADA pelo detector — se o nó de
/// câmera recorta e redimensiona antes de publicar, calibre o fluxo publicado
/// ou use fromHorizontalFov(), que refaz a conta do recorte.
struct CameraCalibration
{
  double fx{600.0};
  double fy{600.0};
  double cx{400.0};
  double cy{400.0};

  /// k1, k2, p1, p2, k3 — da imagem publicada.
  std::array<double, 5> distortion{{0.0, 0.0, 0.0, 0.0, 0.0}};

  int image_width{800};
  int image_height{800};

  /// Se a caixa vem em [0,1] (padrão dos nossos detectores) ou em pixels.
  bool bbox_is_normalized{true};

  /// Extrínsecos: pose da câmera expressa no corpo (FRD).
  double roll{0.0};
  double pitch{0.0};
  double yaw{0.0};
  double tx{0.0};
  double ty{0.0};
  /// Positivo = câmera abaixo do centro do drone.
  double tz{0.0};

  /// Lado real do alvo quadrado, em metros. Usado só pelo PnP.
  double target_size{1.0};

  /// Quanto o resultado do PnP pode se afastar do plano informado antes de ser
  /// descartado, em metros.
  ///
  /// Errar a escala do alvo desloca o ponto AO LONGO DO RAIO, o que sempre o
  /// tira do plano — por isso esta única checagem pega toda a família de erros
  /// de escala: caixa recortada pela borda, alvo de tamanho diferente do
  /// configurado, detecção parcial por oclusão. A folga precisa cobrir a altura
  /// real das bases (que é justamente o motivo de se usar PnP em vez de plano)
  /// sem admitir absurdos como um alvo abaixo do solo.
  double pnp_max_plane_deviation{1.5};

  /// Margem, em pixels, para considerar que a caixa encosta na borda da imagem.
  ///
  /// Caixa recortada tem tamanho menor que o do alvo, e o PnP lê isso como
  /// distância maior. Ver o comentário em projectBySquarePnP.
  double border_margin_px{2.0};

  /// Constrói os intrínsecos a partir do campo de visão da câmera bruta,
  /// reproduzindo o recorte central para quadrado e o redimensionamento que o
  /// nó de câmera aplica antes de publicar.
  ///
  /// Use quando você conhece o FOV (por exemplo, do SDF do Gazebo) mas não
  /// calibrou o fluxo publicado.
  static CameraCalibration fromHorizontalFov(
    double horizontal_fov_rad,
    int original_width,
    int original_height,
    int published_size)
  {
    if (horizontal_fov_rad <= 0.0 || original_width <= 0 || original_height <= 0 ||
      published_size <= 0)
    {
      throw std::invalid_argument("fromHorizontalFov: parâmetros devem ser positivos");
    }

    CameraCalibration c;
    c.image_width = published_size;
    c.image_height = published_size;

    // Distância focal em pixels para a largura original.
    const double f_orig = original_width / (2.0 * std::tan(horizontal_fov_rad * 0.5));

    // Recorte central para o quadrado de lado min(W,H).
    const int crop = std::min(original_width, original_height);
    const double crop_start_x = (original_width > original_height) ?
      (original_width - original_height) * 0.5 : 0.0;
    const double crop_start_y = (original_height > original_width) ?
      (original_height - original_width) * 0.5 : 0.0;

    const double scale = static_cast<double>(published_size) / static_cast<double>(crop);

    c.fx = f_orig * scale;
    c.fy = f_orig * scale;
    c.cx = (original_width * 0.5 - crop_start_x) * scale;
    c.cy = (original_height * 0.5 - crop_start_y) * scale;
    return c;
  }
};

/// Converte detecções de imagem em posições de mundo.
// >>> CONTRATO frames.camera-optica
// A camera na convencao do OpenCV: z para a FRENTE no eixo optico, x para a
// DIREITA na imagem, y para BAIXO na imagem. O corpo em FRD.
//
// Os extrinsecos sao a POSE DA CAMERA EXPRESSA NO CORPO. Em FRD, tz positivo
// quer dizer camera ABAIXO do centro do drone.
//
// Para a camera vertical, olhando para o chao, o mapeamento e:
//
//     imagem +x        ->  corpo +Y (direita)
//     imagem +y        ->  corpo -X (tras)
//     eixo optico +Z   ->  corpo +Z (baixo)
//
// Isso e roll=0, pitch=0, yaw=pi/2. O yaw NAO e pi/2 porque a camera esteja
// fisicamente girada: e porque as convencoes de imagem e de corpo ja diferem
// de 90 graus entre si.
//
// CUIDADO. Extrinsecos NULOS tambem produzem uma camera "olhando para baixo" --
// e com eles a direita da imagem vira a FRENTE do drone. Os dois olham para
// baixo; um deles mede tudo 90 graus fora de lugar, sem erro nenhum. Os
// configs de 2025 discordavam entre si sobre exatamente isto.
//
// Erro de sinal aqui nao aparece como excecao: aparece como o drone pousando
// no lugar errado.
//
// INTRINSECOS: devem descrever a IMAGEM PUBLICADA pelo detector. Se o no de
// camera recorta e redimensiona antes de publicar, calibre o fluxo publicado
// ou use fromHorizontalFov(), que refaz a conta do recorte.
// <<< CONTRATO

class GroundProjector
{
public:
  explicit GroundProjector(const CameraCalibration & calib)
  : calib_(calib)
  {
    if (calib_.fx <= 0.0 || calib_.fy <= 0.0) {
      throw std::invalid_argument("GroundProjector: fx e fy devem ser positivos");
    }
    if (calib_.image_width <= 0 || calib_.image_height <= 0) {
      throw std::invalid_argument("GroundProjector: dimensões da imagem devem ser positivas");
    }

    camera_matrix_ = (cv::Mat_<double>(3, 3) <<
      calib_.fx, 0.0, calib_.cx,
      0.0, calib_.fy, calib_.cy,
      0.0, 0.0, 1.0);

    dist_coeffs_ = (cv::Mat_<double>(1, 5) <<
      calib_.distortion[0], calib_.distortion[1], calib_.distortion[2],
      calib_.distortion[3], calib_.distortion[4]);
  }

  const CameraCalibration & calibration() const {return calib_;}

  /// Cruza o raio do centro da caixa com o plano horizontal z = plane_z.
  ///
  /// `plane_z` é em mundo FRD, então o solo abaixo do drone tem z MAIOR que o
  /// do drone. Barato e estável; erra proporcionalmente ao quanto o alvo real
  /// se afasta do plano suposto.
  Eigen::Vector3d projectToPlane(
    const DronePose & pose,
    const BoundingBox & bbox,
    double plane_z) const
  {
    const auto [u, v] = centerInPixels(bbox);
    const Eigen::Vector3d ray_cam = pixelToCameraRay(u, v);

    const Eigen::Matrix3d R_world_body = rpyToMatrix(pose.rpy.x(), pose.rpy.y(), pose.rpy.z());
    const Eigen::Matrix3d R_world_cam = R_world_body * bodyFromCamera();
    const Eigen::Vector3d camera_world = cameraOriginInWorld(pose, R_world_body);

    const Eigen::Vector3d ray_world = R_world_cam * ray_cam;

    const double denom = ray_world.z();
    if (std::abs(denom) < kEpsilon) {
      // Raio praticamente paralelo ao plano: não há interseção útil. Devolve a
      // projeção vertical da câmera, que é o palpite menos errado disponível.
      Eigen::Vector3d fallback = camera_world;
      fallback.z() = plane_z;
      return fallback;
    }

    const double t = (plane_z - camera_world.z()) / denom;
    if (t < 0.0) {
      // Interseção atrás da câmera — o alvo está acima do plano, ou a pose está
      // errada. Devolve um ponto distante na direção olhada, rebaixado ao plano.
      Eigen::Vector3d far_point = camera_world + kFarDistance * ray_world.normalized();
      far_point.z() = plane_z;
      return far_point;
    }

    return camera_world + t * ray_world;
  }

  /// Estima a posição resolvendo PnP sobre a caixa girada, tratada como um
  /// quadrado plano de lado CameraCalibration::target_size.
  ///
  /// Não supõe altura do alvo — é o que a torna melhor que projectToPlane
  /// quando as bases têm espessura ou estão em alturas diferentes.
  ///
  /// Cai em projectToPlane(pose, bbox, fallback_plane_z) quando a caixa é
  /// pequena demais para ser condicionada ou o PnP não converge.
  Eigen::Vector3d projectBySquarePnP(
    const DronePose & pose,
    const BoundingBox & bbox,
    double fallback_plane_z) const
  {
    const auto [w_px, h_px] = sizeInPixels(bbox);
    if (w_px <= kMinBoxPixels || h_px <= kMinBoxPixels) {
      return projectToPlane(pose, bbox, fallback_plane_z);
    }

    // CAIXA ENCOSTADA NA BORDA: o TAMANHO não é confiável.
    //
    // Todo o poder do PnP vem de comparar o tamanho APARENTE com o tamanho real
    // conhecido. Quando o alvo está saindo do quadro, o detector recorta a
    // caixa na borda da imagem, e o que sobra é menor que o alvo — sem que nada
    // sinalize isso. O PnP então conclui, corretamente para os dados que
    // recebeu, que o alvo está muito mais longe do que está.
    //
    // Medido em SITL, base saindo pela direita a 2,36 m de altura:
    //
    //     cx=0.836  lado=302px  -> PnP (-0.09, -0.65,  -0.06)   a 0,9 m   ok
    //     cx=0.918  lado=244px  -> PnP (-0.10, -0.16,  +0.48)   a 1,4 m   ok
    //     cx=0.959  lado= 63px  -> PnP (-0.41, +5.03, +10.09)   a 6,6 m   FANTASMA
    //     cx=0.970  lado= 46px  -> PnP (-0.55, +7.72, +14.75)   a 9,3 m   FANTASMA
    //
    // A missão perseguia esse fantasma para fora da arena, perdia a detecção no
    // caminho e voltava a varrer — indo e voltando indefinidamente.
    //
    // Na borda, a DIREÇÃO do centro ainda é utilizável; só a escala não é. Por
    // isso caímos na projeção por plano, que não depende do tamanho.
    if (touchesBorder(bbox)) {
      return projectToPlane(pose, bbox, fallback_plane_z);
    }

    const auto [cx_px, cy_px] = centerInPixels(bbox);

    cv::RotatedRect rect(
      cv::Point2f(static_cast<float>(cx_px), static_cast<float>(cy_px)),
      cv::Size2f(static_cast<float>(w_px), static_cast<float>(h_px)),
      static_cast<float>(bbox.rotation * 180.0 / M_PI));

    cv::Point2f raw_corners[4];
    rect.points(raw_corners);

    std::vector<cv::Point2f> image_points(4);
    orderCorners(raw_corners, image_points);

    // ORDEM DOS PONTOS DO OBJETO — não mexa sem ler isto.
    //
    // O SOLVEPNP_IPPE_SQUARE exige exatamente esta ordem, com +Y para CIMA:
    //
    //     0: (-s/2, +s/2)   1: (+s/2, +s/2)   2: (+s/2, -s/2)   3: (-s/2, -s/2)
    //
    // e ela corresponde, nesta ordem, aos cantos da imagem ordenados como
    // superior-esquerdo, superior-direito, inferior-direito, inferior-esquerdo.
    //
    // Com a ordem Y para baixo — que é a intuitiva, já que a imagem tem y
    // crescendo para baixo — o IPPE_SQUARE **devolve sucesso e translação
    // zero**. Não lança, não avisa: só responde que o alvo está exatamente no
    // centro óptico da câmera. Medido:
    //
    //     objeto Y-baixo + ITERATIVE     ok=1  tvec=(0, 0, 5)   correto
    //     objeto Y-baixo + IPPE_SQUARE   ok=1  tvec=(0, 0, 0)   errado
    //     objeto Y-cima  + IPPE_SQUARE   ok=1  tvec=(0, 0, 5)   correto
    //
    // (A versão de 2025 usava a ordem Y-baixo, mas guardava a chamada com
    // `#ifdef cv_SOLVEPNP_IPPE_SQUARE` — macro que não existe, escrita em
    // minúsculas. O guard nunca era verdadeiro, então ela sempre caía no
    // ITERATIVE e funcionava por acidente. Quem "consertasse" aquele #ifdef
    // teria quebrado a fase sem nenhuma mensagem de erro.)
    //
    // Como só usamos a translação, a orientação do referencial do objeto é
    // irrelevante — o que importa é a correspondência ser consistente.
    const float half = static_cast<float>(calib_.target_size * 0.5);
    const std::vector<cv::Point3f> object_points{
      {-half, half, 0.f},    // corresponde ao canto superior esquerdo da imagem
      {half, half, 0.f},     // superior direito
      {half, -half, 0.f},    // inferior direito
      {-half, -half, 0.f}    // inferior esquerdo
    };

    cv::Mat rvec;
    cv::Mat tvec;
    bool solved = false;
    try {
      // IPPE_SQUARE é feito para exatamente este caso (quadrado plano) e é bem
      // mais estável que o iterativo quando o alvo aparece pequeno.
      solved = cv::solvePnP(
        object_points, image_points, camera_matrix_, dist_coeffs_,
        rvec, tvec, false, cv::SOLVEPNP_IPPE_SQUARE);
    } catch (const cv::Exception &) {
      solved = false;
    }

    if (!solved) {
      try {
        solved = cv::solvePnP(
          object_points, image_points, camera_matrix_, dist_coeffs_,
          rvec, tvec, false, cv::SOLVEPNP_ITERATIVE);
      } catch (const cv::Exception &) {
        solved = false;
      }
    }

    if (!solved || tvec.empty()) {
      return projectToPlane(pose, bbox, fallback_plane_z);
    }

    cv::Mat t64;
    tvec.convertTo(t64, CV_64F);
    const Eigen::Vector3d target_in_camera(
      t64.at<double>(0), t64.at<double>(1), t64.at<double>(2));

    const Eigen::Matrix3d R_world_body = rpyToMatrix(pose.rpy.x(), pose.rpy.y(), pose.rpy.z());
    const Eigen::Matrix3d R_world_cam = R_world_body * bodyFromCamera();
    const Eigen::Vector3d camera_world = cameraOriginInWorld(pose, R_world_body);

    const Eigen::Vector3d resultado = camera_world + R_world_cam * target_in_camera;

    // SANIDADE FÍSICA: o alvo tem de estar PERTO DO PLANO.
    //
    // Quem chama esta função sabe onde o solo está — é o `fallback_plane_z`. O
    // alvo pode estar sobre uma base de altura desconhecida, daí a folga, mas
    // não pode estar dez metros abaixo do chão.
    //
    // Esta é a rede que pega qualquer erro de escala, não só o da caixa
    // recortada: alvo de tamanho diferente do configurado em `target_size`,
    // caixa mal ajustada, detecção parcial por oclusão. Em todos esses casos o
    // PnP erra a DISTÂNCIA, e errar a distância desloca o ponto ao longo do
    // raio — o que sempre o afasta do plano. O sintoma é sempre o mesmo, então
    // a checagem também pode ser.
    //
    // No caso medido acima, o fantasma vinha com z = +10.09 m: em FRD, dez
    // metros ABAIXO do solo. Absurdo físico, e portanto trivial de rejeitar.
    if (std::abs(resultado.z() - fallback_plane_z) > calib_.pnp_max_plane_deviation) {
      return projectToPlane(pose, bbox, fallback_plane_z);
    }

    return resultado;
  }

  /// A caixa encosta (ou passa) na borda da imagem?
  ///
  /// Uma caixa recortada pela borda tem tamanho menor que o do alvo, e qualquer
  /// medida que dependa da escala — o PnP, sobretudo — fica errada sem aviso.
  bool touchesBorder(const BoundingBox & bbox) const
  {
    const auto [cx, cy] = centerInPixels(bbox);
    const auto [w, h] = sizeInPixels(bbox);

    // Extensão do retângulo GIRADO projetada em cada eixo da imagem.
    //
    // Usar o raio do círculo circunscrito (semi-diagonal) seria mais simples,
    // mas conservador demais: uma caixa de 400 px numa imagem de 800 só
    // escaparia nos 30% centrais, e o PnP ficaria desligado justamente quando o
    // alvo aparece grande — que é quando ele é mais confiável.
    //
    // Com θ = 0 isto se reduz a w/2 e h/2, como tem de ser.
    const double c = std::abs(std::cos(bbox.rotation));
    const double s = std::abs(std::sin(bbox.rotation));
    const double meia_extensao_x = 0.5 * (w * c + h * s);
    const double meia_extensao_y = 0.5 * (w * s + h * c);

    const double margem = calib_.border_margin_px;

    return cx - meia_extensao_x <= margem ||
           cy - meia_extensao_y <= margem ||
           cx + meia_extensao_x >= calib_.image_width - margem ||
           cy + meia_extensao_y >= calib_.image_height - margem;
  }

  /// Rebaixa um ponto para o plano z = plane_z, mantendo a direção vista da
  /// câmera. Útil quando você confia no PnP para a direção mas conhece a altura
  /// do solo melhor que ele.
  Eigen::Vector3d lockToPlane(
    const DronePose & pose,
    const Eigen::Vector3d & point_world,
    double plane_z) const
  {
    const Eigen::Matrix3d R_world_body = rpyToMatrix(pose.rpy.x(), pose.rpy.y(), pose.rpy.z());
    const Eigen::Vector3d camera_world = cameraOriginInWorld(pose, R_world_body);

    const Eigen::Vector3d ray = point_world - camera_world;
    if (std::abs(ray.z()) < kEpsilon) {
      return point_world;
    }
    const double t = (plane_z - camera_world.z()) / ray.z();
    return camera_world + t * ray;
  }

  /// Origem da câmera em coordenadas de mundo, para a pose dada.
  Eigen::Vector3d cameraOriginInWorld(const DronePose & pose) const
  {
    return cameraOriginInWorld(
      pose, rpyToMatrix(pose.rpy.x(), pose.rpy.y(), pose.rpy.z()));
  }

  /// Centro da caixa em pixels, resolvendo o modo normalizado.
  std::pair<double, double> centerInPixels(const BoundingBox & b) const
  {
    if (calib_.bbox_is_normalized) {
      return {b.center_x * calib_.image_width, b.center_y * calib_.image_height};
    }
    return {b.center_x, b.center_y};
  }

  /// Lados da caixa em pixels, resolvendo o modo normalizado.
  std::pair<double, double> sizeInPixels(const BoundingBox & b) const
  {
    if (calib_.bbox_is_normalized) {
      return {b.width * calib_.image_width, b.height * calib_.image_height};
    }
    return {b.width, b.height};
  }

private:
  static constexpr double kEpsilon = 1e-8;
  static constexpr double kFarDistance = 100.0;
  static constexpr double kMinBoxPixels = 2.0;

  /// R = Rz(yaw) * Ry(pitch) * Rx(roll), destro. Com z para baixo, guinada
  /// positiva é horária vista de cima.
  static Eigen::Matrix3d rpyToMatrix(double roll, double pitch, double yaw)
  {
    return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
           Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
           Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
    }

  Eigen::Matrix3d bodyFromCamera() const
  {
    return rpyToMatrix(calib_.roll, calib_.pitch, calib_.yaw);
  }

  Eigen::Vector3d cameraOriginInWorld(
    const DronePose & pose, const Eigen::Matrix3d & R_world_body) const
  {
    const Eigen::Vector3d t_body_cam(calib_.tx, calib_.ty, calib_.tz);
    return pose.position + R_world_body * t_body_cam;
  }

  /// Pixel → raio unitário no referencial da câmera, já sem distorção.
  Eigen::Vector3d pixelToCameraRay(double u_px, double v_px) const
  {
    cv::Mat src(1, 1, CV_64FC2);
    src.at<cv::Vec2d>(0, 0)[0] = u_px;
    src.at<cv::Vec2d>(0, 0)[1] = v_px;

    cv::Mat dst;
    cv::undistortPoints(src, dst, camera_matrix_, dist_coeffs_);

    const cv::Vec2d p = dst.at<cv::Vec2d>(0, 0);
    return Eigen::Vector3d(p[0], p[1], 1.0).normalized();
  }

  /// Ordena os quatro cantos em superior-esquerdo, superior-direito,
  /// inferior-direito, inferior-esquerdo — a ordem que os pontos do objeto
  /// esperam. Sem isto o PnP resolve para uma pose girada de 90°.
  static void orderCorners(const cv::Point2f in[4], std::vector<cv::Point2f> & out)
  {
    const std::vector<cv::Point2f> pts(in, in + 4);

    int idx_tl = 0;
    int idx_br = 0;
    float min_sum = std::numeric_limits<float>::max();
    float max_sum = std::numeric_limits<float>::lowest();
    for (int i = 0; i < 4; ++i) {
      const float s = pts[i].x + pts[i].y;
      if (s < min_sum) {min_sum = s; idx_tl = i;}
      if (s > max_sum) {max_sum = s; idx_br = i;}
    }

    int idx_tr = 0;
    int idx_bl = 0;
    float max_diff = std::numeric_limits<float>::lowest();
    float min_diff = std::numeric_limits<float>::max();
    for (int i = 0; i < 4; ++i) {
      if (i == idx_tl || i == idx_br) {continue;}
      const float d = pts[i].x - pts[i].y;
      if (d > max_diff) {max_diff = d; idx_tr = i;}
      if (d < min_diff) {min_diff = d; idx_bl = i;}
    }

    out[0] = pts[idx_tl];
    out[1] = pts[idx_tr];
    out[2] = pts[idx_br];
    out[3] = pts[idx_bl];
  }

  CameraCalibration calib_;
  cv::Mat camera_matrix_;
  cv::Mat dist_coeffs_;
};

}  // namespace vision_geometry

#endif  // VISION_GEOMETRY__GROUND_PROJECTOR_HPP_
