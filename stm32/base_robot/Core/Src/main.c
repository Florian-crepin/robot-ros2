#include "main.h"
#include "motorCommand.h"
#include "quadEncoder.h"
#include "captDistIR.h"
#include "VL53L0X.h"
#include "groveLCD.h"
#include <stdbool.h>
#include <geometry_msgs/msg/point.h>
#include <geometry_msgs/msg/vector3.h>

#define ARRAY_LEN 100
#define SAMPLING_PERIOD_ms 5

//################################################
// PARAMETRE A MODIFIER EN FONCTION DU N° ROBOT
#define ROS_DOMAIN_ID 12
//################################################
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;
extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_usart2_tx;

extern I2C_HandleTypeDef hi2c1;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 3000 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

// Déclaration des objets synchronisants !! Ne pas oublier de les créer
xSemaphoreHandle xSemaphore = NULL;
xQueueHandle qhG = NULL;
xQueueHandle qhD = NULL;
xSemaphoreHandle xI2CMutex = NULL;   // bus I2C1 partagé entre le VL53 (task_Decision) et le LCD (task_LCD)

// Les queues qhG / qhD transportent une consigne de vitesse signée (int) :
// positive = marche avant, négative = marche arrière, 0 = arrêt
#define VITESSE_NOMINALE 500    // vitesse au démarrage, avant tout réglage depuis l'IHM
#define VITESSE_MAX      1500   // borne de sécurité sur la vitesse reçue de l'IHM


void SystemClock_Config(void);
void microros_task(void *argument);

// Variables partagées entre task_Decision et microros_task
// (volatile : modifiées par une tâche, lues par une autre)
volatile uint16_t mes_vl53 = 0;        // VL53L0X en mm         -> publié sur /sensor/dist_back
volatile int ir_dist[2] = {0, 0};      // capteurs IR, ADC brut -> publiés sur /sensor/ir0 et /sensor/ir1
volatile int mode = 0;                 // mode reçu de l'IHM sur /command/mode
volatile int vitesse_nominale = VITESSE_NOMINALE; // vitesse réglée par le curseur IHM sur /command/speed
volatile int cam_x = -1;               // barycentre de l'objet rouge en pixels (-1 = rien détecté)
volatile int cam_y = -1;               //   reçu sur /camera/barycentre_position
char command[ARRAY_LEN] = "";          // ordre reçu sur /command/move (était char command[] = "" :
                                       // 1 seul octet -> strcpy débordait sur la mémoire voisine)

// Courbe de vitesse en boucle fermée : consigne et vitesses mesurées (unités encodeur / 5 ms)
// écrites par task_MG / task_MD, publiées par microros_task sur /sensor/vitesse_roues
#define COURBE_VITESSE        1    // 0 = ne plus publier (moins de trafic sur l'UART)
#define PERIODE_COURBE_MS     20   // période de publication de la courbe
volatile int consigne_mesG = 0;
volatile int vitesse_mesG  = 0;
volatile int vitesse_mesD  = 0;

// Seuils d'obstacle (communs à tous les modes)
#define SEUIL_IR_OBSTACLE  2000  // IR avant : valeur ADC brute, plus grand = plus proche
#define SEUIL_ARRIERE_MM   150   // VL53 arrière : en mm
// Modes envoyés par les boutons de l'IHM
#define MODE_AUCUN     0
#define MODE_MANUEL    1
#define MODE_ALEATOIRE 2
#define MODE_TRACKING  3

int Left_first_index_reached = 0;
int Right_first_index_reached = 0;

//========================================================================

#define Te 5
#define tau 290
#define Ti (0.1*tau)
#define Ki (Te/Ti)
#define Kp 0.01     // était 0.003 : roues trop lentes (~2 s). Si elles vibrent / oscillent, redescendre (0.006)

// Duty PWM : 0..199, 100 = moteur au repos -> la correction (P + I) va de -100 à +99
#define DUTY_REPOS 100
#define DUTY_MIN   0
#define DUTY_MAX   199
#define UI_MAX     100.0f   // anti-windup : l'intégrale ne dépasse pas ce que le moteur peut faire

// Correcteur PI d'une roue avec saturation + anti-windup, renvoie le duty à appliquer
static int pi_roue(int consigne, int vitesse, float *ui)
{
	if (vitesse >  3000) vitesse =  3000;
	if (vitesse < -3000) vitesse = -3000;

	int   err = consigne - vitesse;
	float up  = Kp*(float)err;

	*ui += Kp*Ki*(float)err;
	if (*ui >  UI_MAX) *ui =  UI_MAX;
	if (*ui < -UI_MAX) *ui = -UI_MAX;

	int duty = (int)(up + *ui) + DUTY_REPOS;
	if (duty > DUTY_MAX) duty = DUTY_MAX;
	if (duty < DUTY_MIN) duty = DUTY_MIN;
	return duty;
}

// Détection d'obstacles (définies avant task_Decision qui les utilise)
static bool is_back_close(int distance){
	return (mes_vl53 <= distance);
}

static bool is_left_close(int distance){
	return (ir_dist[0] >= distance);
}

static bool is_right_close(int distance){
	return (ir_dist[1] >= distance);
}

static void task_Decision( void *pvParameters )
{
	// période fixe de 5 ms (vTaskDelayUntil), quel que soit le temps de calcul
	TickType_t xLastWakeTime = xTaskGetTickCount();

	for (;;)
	{

        int static consigneG = VITESSE_NOMINALE;
		int static consigneD = VITESSE_NOMINALE;

		int tab_dist[2]; // capteurs IR : valeurs ADC brutes (0-4095)

		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, 1);
		xSemaphoreTake(xI2CMutex, portMAX_DELAY);   // I2C1 partagé avec le LCD
		mes_vl53 = VL53L0X_readRangeContinuousMillimeters();
		xSemaphoreGive(xI2CMutex);
		captDistIR_Get(tab_dist);
		ir_dist[0] = tab_dist[0];  // copie pour la publication ROS
		ir_dist[1] = tab_dist[1];

		// vitesse courante réglée depuis l'IHM (copie locale : modifiée par la tâche micro-ROS)
		// tous les modes s'en servent : avance, rotations, recherche de ligne...
		int V = vitesse_nominale;

		// machine à états : remplir consigneG / consigneD (négatif = marche arrière)
		switch (mode)
		{
			case MODE_MANUEL:

				if (strcmp( command, "avant") == 0) {
					consigneG = V;
					consigneD = V;
				}
				else if (strcmp( command, "arriere") == 0) {
					consigneG = (-1)*V;
					consigneD = (-1)*V;
				}
				else if (strcmp( command, "gauche") == 0) {
					consigneG = ((-1)*V)/2;
					consigneD = V/2;
				}
				else if (strcmp( command, "droite") == 0) {
					consigneG = V/2;
					consigneD = ((-1)*V)/2;
				}
				else if (strcmp( command, "stop") == 0) {
					consigneG = 0;
					consigneD = 0;
				}
				break;
			case MODE_ALEATOIRE:
			{
				// Comportement "aspirateur" : avance tout droit, et dès qu'un obstacle
				// est vu à gauche ou à droite, tourne ~1 s pour changer d'orientation.
				// Si obstacle des deux côtés : tourne vers le côté le plus dégagé.
				// Seulement si vraiment coincé (les 2 IR très proches) : recule 1 s
				// (si l'arrière est libre) puis tourne.
				// Avant chaque changement de sens des roues, pause à vitesse 0 pour que
				// l'asservissement des deux roues reparte de 0 en même temps.
				// Seuils à ajuster plus tard
				const int SEUIL_IR      = SEUIL_IR_OBSTACLE;
				const int SEUIL_BLOQUE  = 2800;  // IR : les 2 au-dessus -> coincé, on recule
				const int SEUIL_ARRIERE = SEUIL_ARRIERE_MM;
				// les moteurs mettent ~2 s à s'arrêter / atteindre leur vitesse
				const TickType_t DUREE_ROTATION = pdMS_TO_TICKS(2500);
				const TickType_t DUREE_RECUL    = pdMS_TO_TICKS(2500);
				const TickType_t DUREE_PAUSE    = pdMS_TO_TICKS(2000);

				enum { ALEA_AVANCE, ALEA_PAUSE, ALEA_RECULE, ALEA_TOURNE };
				static int etat_alea = ALEA_AVANCE;
				static int etat_apres_pause = ALEA_AVANCE; // état à lancer à la fin de la pause
				static int sens_rotation = 1;      // +1 = tourne à droite, -1 = tourne à gauche
				static TickType_t debut_action = 0;

				TickType_t maintenant = xTaskGetTickCount();
				bool gauche  = is_left_close(SEUIL_IR);
				bool droite  = is_right_close(SEUIL_IR);
				bool arriere = is_back_close(SEUIL_ARRIERE);

				switch (etat_alea)
				{
					case ALEA_AVANCE:
						if (gauche && droite) {
							// les 2 côtés voient l'obstacle : tourner vers le côté le plus libre
							sens_rotation = (ir_dist[0] >= ir_dist[1]) ? 1 : -1;
							bool coince = is_left_close(SEUIL_BLOQUE) && is_right_close(SEUIL_BLOQUE);
							// recule seulement si vraiment coincé et rien derrière
							etat_apres_pause = (coince && !arriere) ? ALEA_RECULE : ALEA_TOURNE;
							etat_alea = ALEA_PAUSE;
							debut_action = maintenant;
						}
						else if (gauche) {
							sens_rotation = 1;    // obstacle à gauche -> tourne à droite
							etat_apres_pause = ALEA_TOURNE;
							etat_alea = ALEA_PAUSE;
							debut_action = maintenant;
						}
						else if (droite) {
							sens_rotation = -1;   // obstacle à droite -> tourne à gauche
							etat_apres_pause = ALEA_TOURNE;
							etat_alea = ALEA_PAUSE;
							debut_action = maintenant;
						}
						break;

					case ALEA_PAUSE:
						if ((maintenant - debut_action) >= DUREE_PAUSE) {
							etat_alea = etat_apres_pause;
							debut_action = maintenant;
						}
						break;

					case ALEA_RECULE:
						// on arrête de reculer après 1 s ou si quelque chose est derrière
						if (arriere || (maintenant - debut_action) >= DUREE_RECUL) {
							etat_apres_pause = ALEA_TOURNE;
							etat_alea = ALEA_PAUSE;
							debut_action = maintenant;
						}
						break;

					case ALEA_TOURNE:
						if ((maintenant - debut_action) >= DUREE_ROTATION) {
							etat_apres_pause = ALEA_AVANCE;
							etat_alea = ALEA_PAUSE;
							debut_action = maintenant;
						}
						break;
				}

				// consignes moteurs selon l'état
				if (etat_alea == ALEA_AVANCE) {
					consigneG = V;
					consigneD = V;
				}
				else if (etat_alea == ALEA_PAUSE) {
					consigneG = 0;
					consigneD = 0;
				}
				else if (etat_alea == ALEA_RECULE) {
					consigneG = (-1)*V/2;
					consigneD = (-1)*V/2;
				}
				else { // ALEA_TOURNE : rotation sur place
					consigneG =  sens_rotation*V/2;
					consigneD = -sens_rotation*V/2;
				}
				break;
			}
			case MODE_TRACKING:
			{
				// Suivi de ligne rouge par le barycentre (correcteur PD) + marche avant.
				// erreur = cam_x - centre de l'image (320 px de large -> centre = 160).
				// erreur > 0 : ligne à droite -> tourne à droite (roue G plus rapide)
				// erreur < 0 : ligne à gauche -> tourne à gauche (roue D plus rapide)
				//   consigneG = avance + rotation
				//   consigneD = avance - rotation
				// Le robot ralentit dans les virages (erreur grande) pour ne pas sortir de la ligne.
				// Le terme D (variation de l'erreur entre 2 images) freine la rotation quand
				// la ligne revient vite vers le centre : compense le retard caméra.
				// Ligne perdue : arrêt de l'avance et rotation lente du côté où elle a été vue
				// en dernier, pour la retrouver.
				const int CENTRE_IMAGE      = 320 / 2;
				const int ZONE_MORTE        = 5;                       // px : ligne considérée centrée
				const int VITESSE_AVANCE    = V / 2;    // avance en ligne droite (à régler)
				const int VITESSE_AVANCE_MIN = V / 10;  // avance minimale dans un virage serré
				const int VITESSE_ROT_MAX   = V / 2;    // consigne max de rotation
				const int VITESSE_RECHERCHE = V / 5;    // rotation quand la ligne est perdue
				const int KP_NUM = 3, KP_DEN = 4;  // KP = 0.75 : 160 px -> 120 (baisser pour tourner moins vite)
				const int KD = 4;                  // à régler : plus grand = freine plus tôt

				static int erreur_prec = 0;   // erreur de l'image précédente
				static int derivee     = 0;   // variation de l'erreur entre 2 images (px/image)
				static int x_prec      = -1;
				static int dernier_cote = 0;  // +1 : ligne vue à droite en dernier, -1 : à gauche

				int x = cam_x;   // copie locale (modifiée par la tâche micro-ROS)

				if (x < 0) {
					// ligne perdue : on tourne sur place du côté où on l'a vue en dernier
					consigneG =  dernier_cote * VITESSE_RECHERCHE;
					consigneD = -dernier_cote * VITESSE_RECHERCHE;
					derivee = 0;
					x_prec = -1;
				}
				else {
					int erreur = x - CENTRE_IMAGE;   // -160 .. +160

					// dérivée calculée seulement quand une nouvelle mesure arrive
					if (x != x_prec) {
						derivee = (x_prec < 0) ? 0 : (erreur - erreur_prec);
						erreur_prec = erreur;
						x_prec = x;
					}
					if (erreur > ZONE_MORTE)  dernier_cote =  1;
					if (erreur < -ZONE_MORTE) dernier_cote = -1;

					int rotation = 0;
					if (erreur <= -ZONE_MORTE || erreur >= ZONE_MORTE) {
						rotation = (erreur * KP_NUM) / KP_DEN + KD * derivee;

						// le D peut freiner jusqu'à l'arrêt, mais pas faire tourner dans l'autre sens
						if ((erreur > 0 && rotation < 0) || (erreur < 0 && rotation > 0)) rotation = 0;
					}
					if (rotation >  VITESSE_ROT_MAX) rotation =  VITESSE_ROT_MAX;
					if (rotation < -VITESSE_ROT_MAX) rotation = -VITESSE_ROT_MAX;

					// avance : max quand la ligne est centrée, réduite quand elle est au bord
					int abs_err = (erreur < 0) ? -erreur : erreur;
					int avance  = VITESSE_AVANCE - ((VITESSE_AVANCE - VITESSE_AVANCE_MIN) * abs_err) / CENTRE_IMAGE;
					if (avance < VITESSE_AVANCE_MIN) avance = VITESSE_AVANCE_MIN;

					consigneG = avance + rotation;
					consigneD = avance - rotation;
				}
				break;
			}
			default: // MODE_AUCUN
				break;
		}

		// Sécurité obstacle en modes manuel et tracking (le mode aléatoire gère déjà
		// ses obstacles dans sa machine à états) :
		// consigne = avance + rotation  (avance = (G+D)/2, rotation = (G-D)/2)
		// - obstacle devant (IR gauche ou droit) : on supprime l'avance
		// - obstacle derrière (VL53)             : on supprime le recul
		// La rotation est gardée : le robot peut pivoter pour se dégager.
		if (mode == MODE_MANUEL || mode == MODE_TRACKING)
		{
			int avance   = (consigneG + consigneD) / 2;
			int rotation = (consigneG - consigneD) / 2;
			bool devant  = is_left_close(SEUIL_IR_OBSTACLE) || is_right_close(SEUIL_IR_OBSTACLE);
			bool derriere = is_back_close(SEUIL_ARRIERE_MM);

			if ((avance > 0 && devant) || (avance < 0 && derriere)) {
				consigneG =  rotation;
				consigneD = -rotation;
			}
		}

		xQueueSend(qhG, &consigneG, 0);
		xSemaphoreTake(xSemaphore, portMAX_DELAY);

		xQueueSend(qhD, &consigneD, 0);
		xSemaphoreTake(xSemaphore, portMAX_DELAY);


		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, 0);
		vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(Te));
	}
}


static void task_MG( void *pvParameters )
{
	static float uiL=0.0;

	for (;;)
	{

		int speed_target;
		xQueueReceive(qhG, &speed_target, portMAX_DELAY);

		int vitesse = quadEncoder_GetSpeedL();
		consigne_mesG = speed_target;   // pour la courbe de vitesse
		vitesse_mesG  = vitesse;
		motorLeft_SetDuty(pi_roue(speed_target, vitesse, &uiL));
		xSemaphoreGive( xSemaphore );
	}
}

static void task_MD( void *pvParameters )
{
	static float uiR=0.0;

	for (;;)
	{

		int speed_target;
		xQueueReceive(qhD, &speed_target, portMAX_DELAY);

		int vitesse = quadEncoder_GetSpeedR();
		vitesse_mesD = vitesse;         // pour la courbe de vitesse
		motorRight_SetDuty(pi_roue(speed_target, vitesse, &uiR));
		xSemaphoreGive( xSemaphore );
	}
}

//=========================================================================
// Tâche LCD : affiche le mode courant (ligne 1) et les capteurs IR (ligne 2)
// Le LCD partage le bus I2C1 avec le VL53 -> accès protégé par xI2CMutex
static void task_LCD( void *pvParameters )
{
	int  mode_affiche = -1;   // -1 : force l'affichage au premier passage
	char ligne[17];           // 16 caractères + '\0'

	for (;;)
	{
		int mode_courant = mode;

		xSemaphoreTake(xI2CMutex, portMAX_DELAY);

		// ligne 1 + couleur : seulement quand le mode change
		if (mode_courant != mode_affiche)
		{
			const char *nom;
			unsigned char couleur;
			switch (mode_courant)
			{
				case MODE_MANUEL:    nom = "MANUEL";    couleur = BLUE;  break;
				case MODE_ALEATOIRE: nom = "ALEATOIRE"; couleur = GREEN; break;
				case MODE_TRACKING:  nom = "TRACKING";  couleur = RED;   break;
				default:             nom = "AUCUN";     couleur = WHITE; break;
			}
			snprintf(ligne, sizeof(ligne), "Mode:%-11s", nom);  // complété par des espaces
			groveLCD_setCursor(0, 0);
			groveLCD_putString(ligne);
			groveLCD_setColor(couleur);
			mode_affiche = mode_courant;
		}

		// ligne 2 : valeurs IR gauche / droite (utile pour régler les seuils)
		snprintf(ligne, sizeof(ligne), "G:%-4d D:%-4d   ", ir_dist[0], ir_dist[1]);
		groveLCD_setCursor(0, 1);
		groveLCD_putString(ligne);

		xSemaphoreGive(xI2CMutex);

		vTaskDelay(pdMS_TO_TICKS(250));
	}
}


//=========================================================================
int main(void)
{
  int ret=0;

  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_I2C1_Init();

  motorCommand_Init();
  quadEncoder_Init();
  captDistIR_Init();

  HAL_Delay(500);

  // Affichage via UART2 sur Terminal série $ minicom -D /dev/ttyACM0
  printf("hello\r\n"); // REM : ne pas oublier le \n

  VL53L0X_init();

  ret = VL53L0X_validateInterface();
  if(ret ==0)
  {
	  printf("VL53L0X OK\r\n");
  }
  else
  {
	  printf("!! PROBLEME VL53L0X !!\r\n");
  }
  VL53L0X_startContinuous(0);

  int a, b;
  groveLCD_begin(16,2,0); // !! cette fonction prend du temps
  HAL_Delay(100);
  groveLCD_display();
  a=5; b=2;
  groveLCD_term_printf("%d+%d=%d",a,b,a+b);
  groveLCD_setCursor(0,0);
  groveLCD_term_printf("hello");


  HAL_Delay(50);


  osKernelInitialize();

  xTaskCreate( microros_task, ( const portCHAR * ) "microros_task", 3000 /* stack size */, NULL,  24, NULL );
	xTaskCreate( task_Decision, ( const portCHAR * ) "task_Decision", 128 /* stack size */, NULL, 28, NULL );
	xTaskCreate( task_MG, ( const portCHAR * ) "task_MG", 128 /* stack size */, NULL, 27, NULL );
	xTaskCreate( task_MD, ( const portCHAR * ) "task_MD", 128 /* stack size */, NULL, 26, NULL );
	xTaskCreate( task_LCD, ( const portCHAR * ) "task_LCD", 256 /* stack size (snprintf) */, NULL, 25, NULL );

	xI2CMutex = xSemaphoreCreateMutex();      // protège le bus I2C1 (VL53 + LCD)

	vSemaphoreCreateBinary(xSemaphore);
	xSemaphoreTake( xSemaphore, portMAX_DELAY );

	// chaque élément de la queue = 1 int (la consigne de vitesse signée)
	qhG = xQueueCreate( 1, sizeof(int) );
	qhD = xQueueCreate( 1, sizeof(int) );

  osKernelStart();

  while (1)
  {}

}
//=========================================================================
bool cubemx_transport_open(struct uxrCustomTransport * transport);
bool cubemx_transport_close(struct uxrCustomTransport * transport);
size_t cubemx_transport_write(struct uxrCustomTransport* transport, const uint8_t * buf, size_t len, uint8_t * err);
size_t cubemx_transport_read(struct uxrCustomTransport* transport, uint8_t* buf, size_t len, int timeout, uint8_t* err);

void * microros_allocate(size_t size, void * state);
void microros_deallocate(void * pointer, void * state);
void * microros_reallocate(void * pointer, size_t size, void * state);
void * microros_zero_allocate(size_t number_of_elements, size_t size_of_element, void * state);


// Appelé quand un message arrive sur /command/move (std_msgs/String)
// Pour l'instant : affiche seulement le texte reçu sur UART2 (prévu pour le mode manuel)
void command_move_callback(const void * msgin)
{
  const std_msgs__msg__String * msg = (const std_msgs__msg__String *)msgin;

  // copie bornée à la taille de command (et à la longueur réellement reçue)
  size_t n = msg->data.size;
  if (n >= sizeof(command)) n = sizeof(command) - 1;
  memcpy(command, msg->data.data, n);
  command[n] = '\0';

  printf("Received from HOST: %s\n\r", msg->data.data);
}

// Appelé quand l'IHM publie sur /command/mode (boutons manuel / aléatoire / tracking)
void mode_callback(const void * msgin)
{
  const std_msgs__msg__Int32 * msg = (const std_msgs__msg__Int32 *)msgin;
  mode = msg->data;  // lu par task_Decision
}

// Appelé quand l'IHM publie sur /command/speed (std_msgs/Int32) : curseur de vitesse
void speed_callback(const void * msgin)
{
  const std_msgs__msg__Int32 * msg = (const std_msgs__msg__Int32 *)msgin;
  int v = msg->data;
  if (v < 0) v = 0;
  if (v > VITESSE_MAX) v = VITESSE_MAX;
  vitesse_nominale = v;   // lu par task_Decision
}

// Appelé quand la caméra publie sur /camera/barycentre_position (geometry_msgs/Point)
// Position du barycentre en pixels, (-1, -1) si aucun objet rouge n'est détecté
void cam_position_callback(const void * msgin)
{
  const geometry_msgs__msg__Point * msg = (const geometry_msgs__msg__Point *)msgin;
  cam_x = (int)msg->x;
  cam_y = (int)msg->y;
}


void microros_task(void *argument)
{
  rmw_uros_set_custom_transport( true, (void *) &huart1, cubemx_transport_open,  cubemx_transport_close,  cubemx_transport_write, cubemx_transport_read);

  rcl_allocator_t freeRTOS_allocator = rcutils_get_zero_initialized_allocator();
  freeRTOS_allocator.allocate = microros_allocate;
  freeRTOS_allocator.deallocate = microros_deallocate;
  freeRTOS_allocator.reallocate = microros_reallocate;
  freeRTOS_allocator.zero_allocate =  microros_zero_allocate;

  if (!rcutils_set_default_allocator(&freeRTOS_allocator)) {
      printf("Error on default allocators (line %d)\n", __LINE__);
  }

  // micro-ROS app
  rclc_support_t support;
  rcl_allocator_t allocator;
  allocator = rcl_get_default_allocator();

  // create node
  rcl_node_t node;
  rcl_node_options_t node_ops = rcl_node_get_default_options(); // pour rclc_node_init_with_options() si besoin
  rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
  if (rcl_init_options_init(&init_options, allocator) != RCL_RET_OK) {
      printf("Error on init options (line %d)\n\r", __LINE__);
  }
  if (rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID) != RCL_RET_OK) {
      printf("Error on domain id (line %d)\n\r", __LINE__);
  }

  rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);
  rclc_node_init_default(&node, "STM32_Node","", &support);

  // create publishers (capteurs -> IHM)
  rcl_publisher_t pub_vl53, pub_ir0, pub_ir1;
  rclc_publisher_init_default(&pub_vl53, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "/sensor/dist_back");
  rclc_publisher_init_default(&pub_ir0,  &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "/sensor/ir0");
  rclc_publisher_init_default(&pub_ir1,  &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "/sensor/ir1");
  std_msgs__msg__Int32 vl53_msg, ir0_msg, ir1_msg;

  // Courbe de vitesse en boucle fermée (geometry_msgs/Vector3) :
  //   x = consigne roue gauche, y = vitesse mesurée gauche, z = vitesse mesurée droite
  // Tracer : ros2 run rqt_plot rqt_plot /sensor/vitesse_roues/x /sensor/vitesse_roues/y /sensor/vitesse_roues/z
  // ou host/tools/courbe_vitesse.py (enregistre + trace avec matplotlib)
  rcl_publisher_t pub_vitesse;
  rclc_publisher_init_default(&pub_vitesse, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3), "/sensor/vitesse_roues");
  geometry_msgs__msg__Vector3 vitesse_msg;

  // ---- Subscriber /command/move (std_msgs/String) -> command_move_callback ----
  // Ordres de déplacement envoyés depuis le PC (prévu pour le mode manuel)
  rcl_subscription_t sub_command_move;      // le subscriber
  std_msgs__msg__String command_move_msg;   // buffer où l'executor copie le message reçu
  rclc_subscription_init_default(&sub_command_move,&node,ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),"/command/move");

  // ---- Subscriber /command/mode (std_msgs/Int32) -> mode_callback ----
  // Mode choisi par les boutons de l'IHM : 1 manuel, 2 aléatoire, 3 tracking
  rcl_subscription_t sub_mode;              // le subscriber
  std_msgs__msg__Int32 mode_msg;            // buffer où l'executor copie le message reçu
  rclc_subscription_init_default(&sub_mode, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "/command/mode");

  // ---- Subscriber /camera/barycentre_position (geometry_msgs/Point) -> cam_position_callback ----
  // Le node caméra (video.cpp) publie en best_effort -> le subscriber doit aussi être best_effort
  rcl_subscription_t sub_cam_pos;           // le subscriber
  geometry_msgs__msg__Point cam_pos_msg;    // buffer où l'executor copie le message reçu
  rclc_subscription_init_best_effort(&sub_cam_pos, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Point), "/camera/barycentre_position");

  // ---- Subscriber /command/speed (std_msgs/Int32) -> speed_callback ----
  // Vitesse réglée par le curseur de l'IHM
  rcl_subscription_t sub_speed;             // le subscriber
  std_msgs__msg__Int32 speed_msg;           // buffer où l'executor copie le message reçu
  rclc_subscription_init_default(&sub_speed, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "/command/speed");

  // ---- Executor : appelle le bon callback quand un message arrive (dans rclc_executor_spin_some) ----
  rclc_executor_t executor;
  rclc_executor_init(&executor, &support.context, 4, &allocator); // ! 'NUMBER OF HANDLES' = nombre de subscribers (+ timers)
  rclc_executor_add_subscription(&executor, &sub_command_move, &command_move_msg, &command_move_callback, ON_NEW_DATA);
  rclc_executor_add_subscription(&executor, &sub_mode, &mode_msg, &mode_callback, ON_NEW_DATA);
  rclc_executor_add_subscription(&executor, &sub_cam_pos, &cam_pos_msg, &cam_position_callback, ON_NEW_DATA);
  rclc_executor_add_subscription(&executor, &sub_speed, &speed_msg, &speed_callback, ON_NEW_DATA);

  // Un String a besoin d'un buffer alloué pour recevoir le texte (un Int32 non)
  command_move_msg.data.data = (char * ) malloc(ARRAY_LEN * sizeof(char));
  command_move_msg.data.size = 0;
  command_move_msg.data.capacity = ARRAY_LEN;

  // Latence : l'UART1 vers l'agent est à 115200 bauds (~11 octets/ms). Publier les 3 capteurs
  // à chaque tour occupait l'UART et la tâche plusieurs ms -> la position caméra était lue en retard.
  // Les capteurs ne servent qu'à l'affichage IHM : publiés toutes les ~100 ms seulement,
  // et la réception (spin_some) est faite le plus souvent possible.
  const TickType_t PERIODE_PUB_CAPTEURS = pdMS_TO_TICKS(100);
  TickType_t derniere_pub = xTaskGetTickCount();
  TickType_t derniere_courbe = xTaskGetTickCount();

  for(;;)
  {
	  if ((xTaskGetTickCount() - derniere_pub) >= PERIODE_PUB_CAPTEURS)
	  {
		  derniere_pub = xTaskGetTickCount();
		  vl53_msg.data = mes_vl53;
		  ir0_msg.data  = ir_dist[0];
		  ir1_msg.data  = ir_dist[1];

		  if (rcl_publish(&pub_vl53, &vl53_msg, NULL) != RCL_RET_OK ||
		      rcl_publish(&pub_ir0,  &ir0_msg,  NULL) != RCL_RET_OK ||
		      rcl_publish(&pub_ir1,  &ir1_msg,  NULL) != RCL_RET_OK)
		  {
			  printf("Error publishing (line %d)\n\r", __LINE__);
		  }
	  }
#if COURBE_VITESSE
	  if ((xTaskGetTickCount() - derniere_courbe) >= pdMS_TO_TICKS(PERIODE_COURBE_MS))
	  {
		  derniere_courbe = xTaskGetTickCount();
		  vitesse_msg.x = consigne_mesG;
		  vitesse_msg.y = vitesse_mesG;
		  vitesse_msg.z = vitesse_mesD;
		  rcl_ret_t ret_courbe = rcl_publish(&pub_vitesse, &vitesse_msg, NULL);
		  (void)ret_courbe;   // une valeur perdue sur la courbe n'est pas grave
	  }
#endif
    rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1));
    osDelay(1);
  }
}
//=========================================================================
/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM1 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM4)
  {
    HAL_IncTick();
  }
}
//=========================================================================
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {}
}
//=========================================================================
#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
