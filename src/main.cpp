/**
 * @file VESPINHAUAI2.cpp
 * @author Elizeu Corrêa do Prado (elizeucp01@gmail.com)
 * @brief Programação de Robô de OBR PÉ-DE-PANO.
 * @version 2.32
 * @date 2023-04-06
 * @copyright AOBATech! (c) 2023
 *
 */


#include <ArduinoJson.h>
#include <Arduino.h>
#include <RoboCore_Vespa.h>
#include <Ultrasonic.h>
#include <string>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <WiFiUdp.h>
#include <ArduinoOTA.h>

//Variáveis-------------------------------------------------------------------------------------------------------------------
const int SENSOR_DIREITA = 26;  // Pino Sensor 3
const int SENSOR_CENTRO = 33;   // Pino Sensor 2
const int SENSOR_ESQUERDA = 32; // Pino Sensor 1
float leitura_dir;              // Leitura Sensor 3
float leitura_cen;              // Leitura Sensor 2
float leitura_esq;              // Leitura Sensor 1
int corDir;                     // Cor Sensor 3
int corCen;                     // Cor Sensor 2
int corEsq;                     // Cor Sensor 1
const int PINO_TRIGGER = 23;    // Pino Trigger
const int PINO_ECHO = 19;       // Pino Echo

int corEsqBran;                 // Cor Branca na Esquerda 
int corCenBran;                 // Cor Branca no Centro 
int corDirBran;                 // Cor Branca na Direita 

int corEsqPre;                  // Cor Preta na Esquerda 
int corCenPre;                  // Cor Preta na Centro 
int corDirPre;                  // Cor Preta na Direita 

int corEsqVer;                  // Cor Verde na Esquerda 
int corCenVer;                  // Cor Verde na Centro 
int corDirVer;                  // Cor Verde na Direita 

VespaMotors motores;            // Cria a classe Motores

int velo = 85;                  // Variavel de Velocidade de Movimento

int exec = 0;                   // Variavel de Execução

// Trava de cada Movimento
int lock1 = 1;
int lock2 = 1;
int lock3 = 1;
int lock4 = 1;
int lock5 = 1;
int lock6 = 1;
int lock7 = 1;


//PID---------------
float Kp = 2.7;          // Constante Proporcional
float Ki = 0.0;          // Constante Integral
float Kd = 0.0;          // Constante Derivada
int compensador = 183;

const int velMax = 100;    // Velocidade Máxima do Robô
const int velMin = -88;   // Velocidade Mínima do Robô

int velDir;
int velEsq;

float erro = 0.0;         // Valor de Erro do PID
float P = 0.0;            // Acréscimo Proporcional
float I = 0.0;            // Acréscimo Integral
float D = 0.0;            // Acréscimo Derivado
float ultimo_erro = 0.0;  // Último valor de erro definido

float correcao = 0.0;     // Sinal de Correção do PID

int PID_ON = 1;


//-------------------------------------------------------------------------------------------------------------------------



//Funções------------------------------------------------------------------------------------------------------------------



// Programa os movimentos retos. Com: (Velocidade, Tempo em Segundos(s))
void moverReto(int vel, float delay1)
{

  if(delay1 > 0){

    if (vel < 0) {

    motores.backward(vel * -1);
    delay(delay1 * 1000);
    motores.stop();
  } else {

    motores.forward(vel);
    delay(delay1 * 1000);
    motores.stop();
  } 


  } else if (delay1 == 0){

    if (vel < 0) {

    motores.backward(vel * -1);
    
  } else {

    motores.forward(vel);
    
  } 

  }
  
}

// Programa os movimentos com curvatura. Com: (Velocidade [roda esquerda], Velocidade [roda direita], Tempo em Segundos(s))
void moverCurva(int vel1, int vel2, float delay1)
{

  if (delay1 > 0){

  motores.turn(vel2, vel1);
  delay(delay1 * 1000);
  motores.stop();

  } else if (delay1 == 0) {
  
  motores.turn(vel2, vel1);

  }
  
}

// Retorna a leitura do Ultrassônico em centímetros (cm) 
int sensor_ultrassonico(int pinotrigger,int pinoecho){

  //realiza o pulso de 10 microsegundos no trigger do sensor
  digitalWrite(pinotrigger,HIGH);
  delayMicroseconds(10);
  digitalWrite(pinotrigger,LOW);

  //mede o pulso em microsegundos retornado para o echo do sensor
  //e converte o tempo para distancia ao dividir por 58
  return pulseIn(pinoecho,HIGH)/58;
  
}



// Define as Cores: Preta e Branco (Baseado na Mesa) 
void calibrarCores(){
  
  //CALIBRA AS TAXAS DE REFLETANCIA DE CADA SENSOR, NO BRANCO E PRETO (GRAÇAS A DEUS FUNCIONOU)
  int CALIBRAR = 0;
  int mensagem = 1;
  while (CALIBRAR !=4)
  {
    
  
  
  if (CALIBRAR == 0){
    while(mensagem == 1){
      Serial.println("Defina: BRANCO");
      mensagem = 2;
    }
    
    bool estadoAtual = digitalRead(21);
    if (estadoAtual == false) {

    corEsqBran = analogRead(SENSOR_ESQUERDA);
    corCenBran = analogRead(SENSOR_CENTRO);
    corDirBran = analogRead(SENSOR_DIREITA);

    Serial.println("Valor Definido. ");
    Serial.print("ESQ: ");
    Serial.print(corEsqBran);
    Serial.print("  CEN: ");
    Serial.print(corCenBran);
    Serial.print("  DIR: ");
    Serial.println(corDirBran);
    CALIBRAR = 1;
    delay(1000);
    }
  }   if (CALIBRAR == 1){
      while(mensagem == 2){
      Serial.println("Defina: PRETO");
      mensagem = 5;
      }
      
      bool estadoAtual = digitalRead(21);
      if(estadoAtual == false){

        corEsqPre = analogRead(SENSOR_ESQUERDA);
        corCenPre = analogRead(SENSOR_CENTRO);
        corDirPre = analogRead(SENSOR_DIREITA);

        Serial.println("Valor Definido. ");
        Serial.print("ESQ: ");
        Serial.print(corEsqPre);
        Serial.print("  CEN: ");
        Serial.print(corCenPre);
        Serial.print("  DIR: ");
        Serial.println(corDirPre);
        CALIBRAR = 2;
        delay(1000);

      }


    } if (CALIBRAR == 2){
      while(mensagem == 5){
      Serial.println("Defina: Verde Esquerdo");
      mensagem = 0;
    }
    
    bool estadoAtual = digitalRead(21);
    if (estadoAtual == false) {

    corEsqVer = analogRead(SENSOR_ESQUERDA);
    
    Serial.println("Valor Definido. ");
    Serial.print("ESQ: ");
    Serial.println(corEsqBran);
    CALIBRAR = 3;
    delay(1000);
      }
    } if (CALIBRAR == 3){
      while(mensagem == 0){
      Serial.println("Defina: Verde Direito");
      mensagem = 8;
      }
      
      bool estadoAtual = digitalRead(21);
      if(estadoAtual == false){

        corDirVer = analogRead(SENSOR_DIREITA);

        Serial.println("Valor Definido. ");
        Serial.print("DIR: ");
        Serial.println(corDirVer);
        CALIBRAR = 4;

      }

    }
  }

  delay(3000);



}

// Realiza todas as Leituras dos sensores
void calcularLeituras(){

   
  //Define Leituras
  leitura_esq = analogRead(SENSOR_ESQUERDA);
  leitura_cen = analogRead(SENSOR_CENTRO);
  leitura_dir = analogRead(SENSOR_DIREITA);

  
  //Define a Variação das Cores
  float variation1A = 1.20;
  float variation1B = 0.80;
  float variation1Verde = 1.00;

  float variation2A = 1.07;
  float variation2B = 0.93;
  float variation2Verde = 1.00;

  float variation3A = 1.20;
  float variation3B = 0.80;  
  float variation3Verde = 1.00;                                                                                                                                                                                                  


  //Defines as Cores do Sensor da Esquerda
  if (leitura_esq <= (corEsqBran * variation1A) && leitura_esq >= (corEsqBran * variation1B) && leitura_esq != corEsqVer) {

    corEsq = 1;

  } else if (leitura_esq <= (corEsqPre * variation1A) && leitura_esq >= (corEsqPre *variation1B)) {

    corEsq = 0;

  } else if (leitura_esq <= (corEsqVer * variation1Verde) && leitura_esq >= (corEsqVer *variation1Verde)) {

    corEsq = 2;

  }


  //Defines as Cores do Sensor do Centro
  if (leitura_cen <= (corCenBran * variation2A) && leitura_cen >= (corCenBran * variation2B)) {

    corCen = 1;

  } else if (leitura_cen <= (corCenPre * variation2A) && leitura_cen >= (corCenPre * variation2B)){

    corCen = 0;

  } else if (leitura_cen <= (corCenVer * variation2Verde) && leitura_cen >= (corCenVer * variation2Verde)){

    corCen = 2;

  }


  //Defines as Cores do Sensor da Direita
  if (leitura_dir <= (corDirBran * variation3A) && leitura_dir >= (corDirBran * variation3B && leitura_dir != corDirVer)) {

    corDir = 1;

  } else if (leitura_dir <= (corDirPre * variation3A) && leitura_dir >= (corDirPre * variation3B)){

    corDir = 0;

  } else if (leitura_dir <= (corDirVer * variation3Verde) && leitura_dir >= (corDirVer * variation3Verde)){

    corDir = 2;

  }

  
  //Loop
  Serial.println("---------------------------------");
  Serial.print("Esq: ");
  Serial.print(leitura_esq);
  Serial.print("  Cen: ");
  Serial.print(leitura_cen);
  Serial.print("  Dir: ");
  Serial.println(leitura_dir);
  
  Serial.print("Esq: ");
  Serial.print(corEsq);
  Serial.print("  Cen: ");
  Serial.print(corCen);
  Serial.print("  Dir: ");
  Serial.println(corDir);

  delay(10);
}

// Realiza o Cálculo do Valor PID (Correção de Erro)
void calcularPID(){
  P = erro;                  // Valor Proporcional
  I = I + erro;              // Valor da Integral
  D = erro - ultimo_erro;    // Valor da Derivativa
  correcao = ((Kp * P) + (Ki * I) + (Kd * D));   // Calculo da correcção do controle PID
  ultimo_erro = erro;                          // Muda o valor do erro anterior

  // Define a Velocidade
  velDir = velo + correcao;
  velEsq = velo - correcao;

  //Limita a Velocidade Máxima e Mínima de Ambos os Motores
  if(velDir > velMax){ 
    velDir = velMax; 
  } 
  
  if(velDir < velMin){ 
    velDir = velMin; 
  }
  
  if(velEsq > velMax){ 
    velEsq = velMax; 
  } 
  
  if(velEsq < velMin){ 
    velEsq = velMin; 
  }

  Serial.println(correcao);
}




// Se move com o PID
void PID_DEUSEFIEL_OBGJESUS_THANKSGOD_ALELOHIA(){
  if (PID_ON == 1)
  {
    calcularLeituras();
    erro = ((leitura_esq + compensador) - leitura_dir);
    calcularPID();
    moverCurva(velEsq, velDir, 0);
  }    
 }

// Lógica completa do Seguidor de Linha
void SEGUELINHA(){

  
  PID_DEUSEFIEL_OBGJESUS_THANKSGOD_ALELOHIA();
  
  calcularLeituras();

  if(sensor_ultrassonico(PINO_TRIGGER, PINO_ECHO) < 7){
    PID_ON = 0;
  } 
}


//-------------------------------------------------------------------------------------------------------------------------


//Setup--------------------------------------------------------------------------------------------------------------------
void setup()
{
  
  pinMode(SENSOR_DIREITA, INPUT);  //Configuracao do sensor 3 como entrada
  pinMode(SENSOR_CENTRO, INPUT);   //Configuracao do sensor 2 como entrada
  pinMode(SENSOR_ESQUERDA, INPUT); //Configuracao do sensor 1 como entrada
  pinMode(PINO_TRIGGER,OUTPUT);    //Configuracao do pino trigger como saida
  pinMode(PINO_ECHO,INPUT);        //Configuracao do pino echo como entrada
  pinMode(21, INPUT_PULLUP);       //Configuracao do Botão de Uso Geral como entrada
  pinMode(15, OUTPUT);

  digitalWrite(PINO_TRIGGER, LOW); //Inicia desligando o pino trigger
  Serial.begin(115200);            //Inicia a comunicação serial

  /**/
  calibrarCores();
  
}
//-----------------------------------------------------------------------------------------------------------------------------------------



//Loop-------------------------------------------------------------------------------------------------------------------------------------
void loop()
{
  SEGUELINHA();
}
//----------------------------------------------------------------------------------------------------------------------------------------