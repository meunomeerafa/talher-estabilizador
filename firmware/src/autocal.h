#pragma once
#include <stdbool.h>
bool autocal_needed(void);   // flash sem calibração completa
void autocal_run(void);      // calibração automática guiada pelo OLED (bloqueia a tarefa que chamar)
