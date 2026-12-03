/*
===========================================================================
               TCV + PLATO ROTATIVO + GRBL Bridge para ESP32
===========================================================================
*/

// Pines UART GRBL
#define RXD2 17
#define TXD2 16

// Pines TCV (Eje Vertical)
#define SENSOR_ARRIBA 27
#define ENCODER       14
#define RPWM          19
#define LPWM          18
#define EN            23

// Pines Plato Rotativo
#define SENSOR12      12
#define SENSOR13      13

// Parámetros TCV
#define VELOCIDAD        180
#define PASOS_MOVIMIENTO 50

// ===========================================================================
// ENUMS Y VARIABLES GLOBALES
// ===========================================================================

// --- Eje TCV ---
enum PosicionTCV {
  TCV_POS_ARRIBA,
  TCV_POS_ABAJO,
  TCV_POS_DESCONOCIDA
};

enum EstadoMovimientoTCV {
  TCV_MOV_PARADO,
  TCV_MOV_SUBIENDO,
  TCV_MOV_BAJANDO,
  TCV_MOV_HOMING
};

PosicionTCV posicionActualTCV = TCV_POS_DESCONOCIDA;
EstadoMovimientoTCV estadoMovimientoTCV = TCV_MOV_PARADO;
bool homeRealizadoTCV = false;
long encoderCount = 0;
bool encoderAnterior = false;

// --- Plato Rotativo ---
enum Cuadrante {
  NORTE = 0,
  ESTE  = 1,
  SUR   = 2,
  OESTE = 3,
  DESCONOCIDO = 4
};

enum EstadoPlato {
  PLATO_PARADO,
  PLATO_HOMING,
  PLATO_HOMING_ANTIHORARIO, 
  PLATO_MOVIENDO,
  PLATO_MOVIENDO_ANTIHORARIO 
};

enum SubEstadoMovimientoPlato {
  SALIDA_NORTE_ESPERA_00,
  SALIDA_NORTE_ESPERA_01,
  SALIDA_NORTE_ESPERA_00_FINAL,
  SALIDA_ESTÁNDAR_ESPERA_00,
  ESPERANDO_SIGUIENTE_CHAPA
};

EstadoPlato estadoPlato = PLATO_PARADO;
SubEstadoMovimientoPlato subEstadoMovPlato = SALIDA_ESTÁNDAR_ESPERA_00;
Cuadrante posicionPlato = DESCONOCIDO;
Cuadrante destinoPlato  = DESCONOCIDO;
bool homeRealizadoPlato = false;
bool homeAntihorarioSalióDeNorte = false;

int conteoEventos10 = 0;
unsigned long ultimoTiempoPulso10 = 0;
bool estado11Anterior = false;
bool estado10Anterior = false;
unsigned long tiempoInicioPlato = 0;
const unsigned long TIMEOUT_PLATO_MS = 80000;

// --- Sistema ---
String comando = "";

// ===========================================================================
// SECCIÓN TCV (EJE VERTICAL)
// ===========================================================================

void motorStop() {
  analogWrite(RPWM, 0);
  analogWrite(LPWM, 0);
}

void motorSubir() {
  analogWrite(LPWM, 0);
  analogWrite(RPWM, VELOCIDAD);
}

void motorBajar() {
  analogWrite(RPWM, 0);
  analogWrite(LPWM, VELOCIDAD);
}

void actualizarEncoder() {
  bool estado = digitalRead(ENCODER);
  if (estado && !encoderAnterior) {
    encoderCount++;
  }
  encoderAnterior = estado;
}

void iniciarHomeTCV() {
  if (estadoMovimientoTCV != TCV_MOV_PARADO) {
    Serial.println("TCVSEMC");
    return;
  }
  Serial.println("TCVSHI");
  motorSubir();
  estadoMovimientoTCV = TCV_MOV_HOMING;
}

void iniciarSubidaTCV() {
  if (!homeRealizadoTCV) {
    Serial.println("TCVSEH");
    return;
  }
  if (estadoMovimientoTCV != TCV_MOV_PARADO) {
    Serial.println("TCVSEMC");
    return;
  }
  if (posicionActualTCV == TCV_POS_ARRIBA) {
    Serial.println("TCVSEAR");
    return;
  }
  encoderCount = 0;
  motorSubir();
  estadoMovimientoTCV = TCV_MOV_SUBIENDO;
  Serial.println("TCVSS");
}

void iniciarBajadaTCV() {
  if (!homeRealizadoTCV) {
    Serial.println("TCVSEH");
    return;
  }
  if (estadoMovimientoTCV != TCV_MOV_PARADO) {
    Serial.println("TCVSEMC");
    return;
  }
  if (posicionActualTCV == TCV_POS_ABAJO) {
    Serial.println("TCVSEAB");
    return;
  }
  encoderCount = 0;
  motorBajar();
  estadoMovimientoTCV = TCV_MOV_BAJANDO;
  Serial.println("TCVSB");
}

void detenerMovimientoTCV() {
  motorStop();
  estadoMovimientoTCV = TCV_MOV_PARADO;
  Serial.println("TCVSD");
}

void mostrarEstadoTCV() {
  Serial.println("\n===== TCV =====");
  Serial.println(homeRealizadoTCV ? "HOME=1" : "HOME=0");
  bool sensorArr = digitalRead(SENSOR_ARRIBA);
  Serial.println(sensorArr ? "SENSOR=1" : "SENSOR=0");
  Serial.print("ENCODER="); Serial.println(encoderCount);
  Serial.print("POS= ");
  switch (posicionActualTCV) {
    case TCV_POS_ARRIBA: Serial.println("ARRIBA"); break;
    case TCV_POS_ABAJO: Serial.println("ABAJO"); break;
    default: Serial.println("DESCONOCIDA"); break;
  }
  Serial.print("MOV= ");
  switch (estadoMovimientoTCV) {
    case TCV_MOV_PARADO: Serial.println("PARADO"); break;
    case TCV_MOV_SUBIENDO: Serial.println("SUBIENDO"); break;
    case TCV_MOV_BAJANDO: Serial.println("BAJANDO"); break;
    case TCV_MOV_HOMING: Serial.println("HOMING"); break;
  }
  Serial.println("================");
}

void procesarMovimientoTCV() {
  actualizarEncoder();

  if (estadoMovimientoTCV == TCV_MOV_HOMING) {
    if (digitalRead(SENSOR_ARRIBA)) {
      motorStop();
      homeRealizadoTCV = true;
      posicionActualTCV = TCV_POS_ARRIBA;
      estadoMovimientoTCV = TCV_MOV_PARADO;
      Serial.println("TCVSHC");
    }
    return;
  }

  if (estadoMovimientoTCV == TCV_MOV_SUBIENDO) {
    if (digitalRead(SENSOR_ARRIBA)) {
      motorStop();
      posicionActualTCV = TCV_POS_ARRIBA;
      estadoMovimientoTCV = TCV_MOV_PARADO;
      Serial.println("TCVSSS");
      return;
    }
    if (encoderCount >= PASOS_MOVIMIENTO) {
      motorStop();
      posicionActualTCV = TCV_POS_ARRIBA;
      estadoMovimientoTCV = TCV_MOV_PARADO;
      Serial.println("TCVSARC");
      return;
    }
  }

  if (estadoMovimientoTCV == TCV_MOV_BAJANDO) {
    if (encoderCount >= PASOS_MOVIMIENTO) {
      motorStop();
      posicionActualTCV = TCV_POS_ABAJO;
      estadoMovimientoTCV = TCV_MOV_PARADO;
      Serial.println("TCVSABC");
      return;
    }
  }
}

// ===========================================================================
// SECCIÓN PLATO ROTATIVO
// ===========================================================================

void iniciarMovimientoPlato() {
  Serial.println("TCVPGH");
  Serial2.println("$J=G91 Y-1000 F100");
}

void iniciarMovimientoAntihorarioPlato() {
  Serial.println("TCVPGA");
  Serial2.println("$J=G91 Y1000 F100");
}

void detenerMovimientoPlato() {
  Serial.println("TCVPD");
  Serial2.write((uint8_t)0x85);
}

const char* nombrePosicionPlato(Cuadrante p) {
  switch (p) {
    case NORTE: return "NORTE";
    case ESTE:  return "ESTE";
    case SUR:   return "SUR";
    case OESTE: return "OESTE";
    default:    return "DESCONOCIDO";
  }
}

void iniciarHomePlato() {
  if (estadoPlato != PLATO_PARADO) {
    Serial.println("TCVPEMC");
    return;
  }
  bool s12 = digitalRead(SENSOR12);
  bool s13 = digitalRead(SENSOR13);

  if (s12 && s13) {
    posicionPlato = NORTE;
    homeRealizadoPlato = true;
    Serial.println("TCVPHNN");
    return;
  }

  estado11Anterior = (s12 && s13);
  estado10Anterior = (s12 && !s13);
  estadoPlato = PLATO_HOMING;
  tiempoInicioPlato = millis();

  iniciarMovimientoPlato();
  Serial.println("TCVPHI");
}

void iniciarHomeAntihorarioPlato() {
  if (estadoPlato != PLATO_PARADO) {
    Serial.println("TCVPEMC");
    return;
  }
  if (posicionPlato != NORTE) {
    Serial.println("TCVPEG");
    return;
  }

  bool s12 = digitalRead(SENSOR12);
  bool s13 = digitalRead(SENSOR13);

  estado11Anterior = (s12 && s13);
  estado10Anterior = (s12 && !s13);
  estadoPlato = PLATO_HOMING_ANTIHORARIO;
  homeAntihorarioSalióDeNorte = false; 
  tiempoInicioPlato = millis();

  iniciarMovimientoAntihorarioPlato();
  Serial.println("TCVPHPI");
}

void moverPlato(Cuadrante destino) {
  if (!homeRealizadoPlato) {
    Serial.println("TCVPEHH");
    return;
  }
  if (estadoPlato != PLATO_PARADO) {
    Serial.println("TCVPEMC");
    return;
  }
  if (destino == posicionPlato) {
    Serial.println("TCVPEDD");
    return;
  }

  if ((posicionPlato >= destino) || (posicionPlato == SUR && destino == ESTE)) {
    Serial.println("TCVPECFR");
    return; 
  }

  destinoPlato = destino;

  if (posicionPlato == NORTE) {
    subEstadoMovPlato = SALIDA_NORTE_ESPERA_00;
    Serial.println("TCVPMSH");
  } else {
    subEstadoMovPlato = SALIDA_ESTÁNDAR_ESPERA_00;
    Serial.println("TCVPMHI");
  }

  bool s12 = digitalRead(SENSOR12);
  bool s13 = digitalRead(SENSOR13);
  estado11Anterior = (s12 && s13);
  estado10Anterior = (s12 && !s13);
  estadoPlato = PLATO_MOVIENDO;
  tiempoInicioPlato = millis();

  if (posicionPlato == NORTE && destinoPlato == ESTE) {
    Serial.println("TCVPMNE");
  } else if (posicionPlato == ESTE && destinoPlato == SUR) {
    Serial.println("TCVPMES");
  } else if (posicionPlato == SUR && destinoPlato == OESTE) {
    Serial.println("TCVPMSO");
  }

  iniciarMovimientoPlato();
}

void moverPlatoAntihorario(Cuadrante destino) {
  if (!homeRealizadoPlato) {
    Serial.println("TCVPEHA");
    return;
  }
  if (estadoPlato != PLATO_PARADO) {
    Serial.println("TCVPEMC");
    return;
  }
  if (destino == SUR && posicionPlato != NORTE) {
    Serial.println("TCVPECOI");
    return;
  }
  if (destino == posicionPlato) {
    Serial.println("TCVPEDD");
    return;
  }

  destinoPlato = destino;
  conteoEventos10 = 0;
  ultimoTiempoPulso10 = 0;

  bool s12 = digitalRead(SENSOR12);
  bool s13 = digitalRead(SENSOR13);
  estado11Anterior = (s12 && s13);
  estado10Anterior = (s12 && !s13);
  estadoPlato = PLATO_MOVIENDO_ANTIHORARIO;
  tiempoInicioPlato = millis();

  Serial.println("TCVPMAB");

  iniciarMovimientoAntihorarioPlato();
}

void actualizarPosicionPlatoActual(Cuadrante nuevaPos) {
  posicionPlato = nuevaPos;
  
  switch (posicionPlato) {
    case NORTE: Serial.println("TCVPPAH"); break;
    case ESTE:  Serial.println("TCVPPAE"); break;
    case SUR:   Serial.println("TCVPPAS"); break;
    case OESTE: Serial.println("TCVPPAO"); break;
    default:    break;
  }

  if (posicionPlato == destinoPlato) {
    detenerMovimientoPlato();
    estadoPlato = PLATO_PARADO;
    Serial.println("TCVPMF");
  } else {
    if (posicionPlato == NORTE) {
      subEstadoMovPlato = SALIDA_NORTE_ESPERA_00;
    } else {
      subEstadoMovPlato = SALIDA_ESTÁNDAR_ESPERA_00;
    }
  }
}

void mostrarEstadoPlato() {
  bool s12 = digitalRead(SENSOR12);
  bool s13 = digitalRead(SENSOR13);

  Serial.println("\n===== PLATO =====");
  Serial.println(homeRealizadoPlato ? "HOME=1" : "HOME=0");
  Serial.print("IO12= "); Serial.println(s12 ? "1" : "0");
  Serial.print("IO13= "); Serial.println(s13 ? "1" : "0");
  Serial.print("POS= "); Serial.println(nombrePosicionPlato(posicionPlato));
  Serial.print("ESTADO= ");
  switch (estadoPlato) {
    case PLATO_PARADO: Serial.println("PARADO"); break;
    case PLATO_HOMING: Serial.println("HOMING_HORARIO"); break;
    case PLATO_HOMING_ANTIHORARIO: Serial.println("HOMING_ANTIHORARIO"); break;
    case PLATO_MOVIENDO: Serial.println("MOVIENDO"); break;
    case PLATO_MOVIENDO_ANTIHORARIO: Serial.println("MOVIENDO_ANTIHORARIO"); break;
  }
  Serial.println("=================");
}

void procesarPlato() {
  bool s12 = digitalRead(SENSOR12);
  bool s13 = digitalRead(SENSOR13);

  bool estado11 = (s12 && s13);
  bool estado10 = (s12 && !s13);
  bool estado01 = (!s12 && s13);
  bool estado00 = (!s12 && !s13);

  if (estadoPlato != PLATO_PARADO) {
    if ((millis() - tiempoInicioPlato) > TIMEOUT_PLATO_MS) {
      detenerMovimientoPlato();
      estadoPlato = PLATO_PARADO;
      Serial.println("TCVPETO");
    }
  }

  if (estadoPlato == PLATO_HOMING) {
    if (estado11 && !estado11Anterior) {
      detenerMovimientoPlato();
      posicionPlato = NORTE;
      homeRealizadoPlato = true;
      estadoPlato = PLATO_PARADO;
      Serial.println("TCVPHC");
    }
  } 
  else if (estadoPlato == PLATO_HOMING_ANTIHORARIO) {
    if (!homeAntihorarioSalióDeNorte) {
      if (estado00) {
        homeAntihorarioSalióDeNorte = true;
        Serial.println("TCVPHPP");
      }
    } else {
      if (estado11 && !estado11Anterior) {
        detenerMovimientoPlato();
        posicionPlato = NORTE;
        homeRealizadoPlato = true;
        estadoPlato = PLATO_PARADO;
        Serial.println("TCVPHPC");
      }
    }
  }
  else if (estadoPlato == PLATO_MOVIENDO_ANTIHORARIO) {
    if (destinoPlato == SUR) {
      if (estado10 && !estado10Anterior) {
        if ((millis() - ultimoTiempoPulso10) > 150) {
          conteoEventos10++;
          ultimoTiempoPulso10 = millis(); 
          
          if (conteoEventos10 == 5) {
            conteoEventos10 = 0; 
            actualizarPosicionPlatoActual(SUR);
          }
        }
      }
    } 
    else if (destinoPlato == NORTE) {
      if (estado11 && !estado11Anterior) {
        conteoEventos10 = 0;
        actualizarPosicionPlatoActual(NORTE);
      }
    }
  }
  else if (estadoPlato == PLATO_MOVIENDO) {
    switch (subEstadoMovPlato) {
      case SALIDA_NORTE_ESPERA_00:
        if (estado00) { subEstadoMovPlato = SALIDA_NORTE_ESPERA_01; }
        break;

      case SALIDA_NORTE_ESPERA_01:
        if (estado01) { subEstadoMovPlato = SALIDA_NORTE_ESPERA_00_FINAL; }
        break;

      case SALIDA_NORTE_ESPERA_00_FINAL:
        if (estado00) {
          subEstadoMovPlato = ESPERANDO_SIGUIENTE_CHAPA;
        }
        break;

      case SALIDA_ESTÁNDAR_ESPERA_00:
        if (estado00) {
          subEstadoMovPlato = ESPERANDO_SIGUIENTE_CHAPA;
        }
        break;

      case ESPERANDO_SIGUIENTE_CHAPA:
        if (estado10 && !estado10Anterior) {
          if (posicionPlato == OESTE) {
            subEstadoMovPlato = SALIDA_ESTÁNDAR_ESPERA_00; 
          } else {
            Cuadrante siguiente = (Cuadrante)(((int)posicionPlato + 1) % 4);
            actualizarPosicionPlatoActual(siguiente);

            if (estadoPlato == PLATO_MOVIENDO) {
              subEstadoMovPlato = SALIDA_ESTÁNDAR_ESPERA_00;
            }
          }
        }

        if (estado11 && !estado11Anterior) {
          if (posicionPlato == OESTE) {
            actualizarPosicionPlatoActual(NORTE);
          }
        }
        break;
    }
  }

  estado10Anterior = estado10;
  estado11Anterior = estado11;
}

// ===========================================================================
// RUTINA CENTRALIZADA DE COMANDOS
// ===========================================================================

void procesarComandoGlobal(String cmd) {
  cmd.trim();
  // Si está vacío, no procesar nada
  if (cmd.length() == 0) return;

  // --- Comandos TCV ---
  if (cmd == "TCVHomeE")       { iniciarHomeTCV(); return; }
  if (cmd == "TCVArriba")      { iniciarSubidaTCV(); return; }
  if (cmd == "TCVAbajo")       { iniciarBajadaTCV(); return; }
  if (cmd == "TCVDetener")     { detenerMovimientoTCV(); return; }
  if (cmd == "TCVEstado")      { mostrarEstadoTCV(); return; }

  // --- Comandos Plato Rotativo ---
  if (cmd == "TCVNorte")       { iniciarHomePlato(); return; }
  if (cmd == "TCVHomeP")       { iniciarHomeAntihorarioPlato(); return; } 
  if (cmd == "TCVCOI")         { moverPlatoAntihorario(SUR); return; } 
  if (cmd == "TCVCOO")         { moverPlatoAntihorario(NORTE); return; } 
  if (cmd == "TCVEste")        { moverPlato(ESTE); return; }
  if (cmd == "TCVSur")         { moverPlato(SUR); return; }
  if (cmd == "TCVOeste")       { moverPlato(OESTE); return; }
  if (cmd == "TCVEstadoPlato") { mostrarEstadoPlato(); return; }

  // Todo lo demás se reenvía a GRBL por Serial2
  Serial2.println(cmd);
}

// ===========================================================================
// SETUP
// ===========================================================================

void setup() {
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, RXD2, TXD2);

  // Setup Eje TCV
  pinMode(SENSOR_ARRIBA, INPUT_PULLUP);
  pinMode(ENCODER, INPUT_PULLUP);
  pinMode(RPWM, OUTPUT);
  pinMode(LPWM, OUTPUT);
  pinMode(EN, OUTPUT);
  digitalWrite(EN, HIGH);
  motorStop();

  // Setup Plato Rotativo
  pinMode(SENSOR12, INPUT_PULLUP);
  pinMode(SENSOR13, INPUT_PULLUP);

  // ESPERAR UN MOMENTO Y ENVIAR CADENA DE BIENVENIDA DE GRBL
  // Esto hace que GrblControler reconozca la placa de inmediato al abrir el puerto.
  delay(500);
  Serial.println("\r\nGrbl 1.1f ['$' for help]");
}

// ===========================================================================
// LOOP PRINCIPAL
// ===========================================================================

void loop() {
  // Ejecución en paralelo de ambas lógicas de control
  procesarMovimientoTCV();
  procesarPlato();

  // Escucha del Monitor Serie / Software de Control (Comandos de entrada)
  while (Serial.available()) {
    char c = Serial.read();

    // Capturar el carácter de reinicio por software en tiempo real de GRBL (Ctrl+X / 0x18)
    if (c == 0x18) {
      Serial2.write(0x18); // Enviar reset a GRBL físico
      Serial.println("\r\nGrbl 1.1f ['$' for help]"); // Responder al software localmente
      comando = "";
      continue;
    }

    if (c == '\n' || c == '\r') {
      if (comando.length() > 0) {
        procesarComandoGlobal(comando);
        comando = "";
      }
    } else {
      // Evitar guardar caracteres de control en tiempo real como '?' (status), '~' (start) o '!' (feed hold)
      if (c == '?' || c == '~' || c == '!') {
        Serial2.write(c); // Pasarlo directo a GRBL sin procesarlo como comando local
      } else {
        comando += c;
      }
    }
  }

  // Puente bidireccional desde GRBL (Serial2) de vuelta al Monitor Serie / Software de PC
  while (Serial2.available()) {
    Serial.write(Serial2.read());
  }
}
