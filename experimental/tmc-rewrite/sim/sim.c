// Simulation hors carte du buffer.c de ce dépôt : le fichier est compilé tel
// quel avec de faux en-têtes Klipper (stubs/), une fausse horloge 48 MHz et de
// fausses broches. Le banc décode les trames UART bit-bang envoyées au TMC et
// note chaque changement de la broche EN, tour de tâche par tour de tâche.
// Ce n'est PAS un essai sur matériel : il vérifie la LOGIQUE et l'ordre des
// écritures, pas l'électronique.
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>

#include "autoconf.h"
#include "board/gpio.h"
#include "board/misc.h"
#include "sched.h"

#define P(port, n) (((port) - 'A') * 16 + (n))
#define PIN_UART P('B', 1)
#define PIN_EN   P('A', 6)
#define PIN_H1   P('B', 2)
#define PIN_H2   P('B', 3)
#define PIN_H3   P('B', 4)
#define PIN_FIL  P('B', 7)
#define PIN_K1   P('B', 13)
#define PIN_K2   P('B', 12)
#define PIN_FS   P('B', 5)
#define PIN_BS   P('B', 6)
#define TICKS_PER_MS 48000u

// ---- fausse horloge : avance à chaque lecture (les boucles d'attente finissent)
static uint32_t now_t = 1000;
uint32_t timer_read_time(void) { now_t += 40; return now_t; }

// ---- fausses broches
static uint8_t in_val[64];
static uint8_t out_val[64];
struct gpio_in gpio_in_setup(uint32_t pin, int32_t pull) { (void)pull; struct gpio_in g = { pin }; return g; }
uint8_t gpio_in_read(struct gpio_in g) { return in_val[g.pin]; }
struct gpio_out gpio_out_setup(uint32_t pin, uint8_t val) { out_val[pin] = val; struct gpio_out g = { pin }; return g; }

static int woke;
void sched_wake_tasks(void) { woke = 1; }

// ---- journal
enum { EV_WRITE, EV_EN };
struct ev { int kind; uint8_t reg; uint32_t val; int en; uint32_t t_start, t_end; int turn; int crc_ok; };
static struct ev evs[4096];
static int nev, turn_no, bytes_this_turn, max_bytes_turn;

static uint8_t tmc_crc_ref(const uint8_t *d, int len)
{
    uint8_t crc = 0;
    for (int i = 0; i < len; i++) {
        uint8_t cur = d[i];
        for (int j = 0; j < 8; j++) {
            if ((crc >> 7) ^ (cur & 1)) crc = (uint8_t)((crc << 1) ^ 0x07);
            else crc = (uint8_t)(crc << 1);
            cur >>= 1;
        }
    }
    return crc;
}

static int bitpos; static uint8_t cur_byte, dg[8]; static int dgpos; static uint32_t dg_t0;
static int frame_err;

void gpio_out_write(struct gpio_out g, uint8_t val)
{
    out_val[g.pin] = val;
    if (g.pin == PIN_EN) {
        evs[nev++] = (struct ev){ EV_EN, 0, 0, val, now_t, now_t, turn_no, 1 };
        return;
    }
    if (g.pin != PIN_UART)
        return;
    if (bitpos == 0) {                       // bit de start
        if (val != 0) frame_err++;
        if (dgpos == 0) dg_t0 = now_t;
        cur_byte = 0; bitpos = 1; return;
    }
    if (bitpos <= 8) { cur_byte |= (uint8_t)((val & 1) << (bitpos - 1)); bitpos++; return; }
    if (val != 1) frame_err++;               // bit de stop
    bitpos = 0;
    dg[dgpos++] = cur_byte; bytes_this_turn++;
    if (dgpos == 8) {
        dgpos = 0;
        uint32_t v = ((uint32_t)dg[3] << 24) | ((uint32_t)dg[4] << 16) | ((uint32_t)dg[5] << 8) | dg[6];
        int ok = (dg[0] == 0x05 && dg[1] == 0x00 && (dg[2] & 0x80) && tmc_crc_ref(dg, 7) == dg[7]);
        // fin réelle du datagramme = après le dernier bit de stop (1 temps bit plus tard)
        evs[nev++] = (struct ev){ EV_WRITE, (uint8_t)(dg[2] & 0x7F), v, 0, dg_t0,
                                  now_t + CONFIG_CLOCK_FREQ / 9600, turn_no, ok };
    }
}

void buffer_init(void);
void buffer_task(void);

static void run_ms(uint32_t ms)              // fait tourner la tâche pendant ms
{
    uint32_t t0 = now_t;
    while ((uint32_t)(now_t - t0) < ms * TICKS_PER_MS) {
        woke = 0; bytes_this_turn = 0; turn_no++;
        buffer_task();
        if (bytes_this_turn > max_bytes_turn) max_bytes_turn = bytes_this_turn;
        now_t += woke ? 960u : 100u * TICKS_PER_MS;   // tour immédiat, sinon réveil 100 ms
    }
}

static const char *regname(uint8_t r)
{
    switch (r) { case 0x00: return "GCONF"; case 0x10: return "IHOLD_IRUN"; case 0x22: return "VACTUAL";
                 case 0x6C: return "CHOPCONF"; case 0x70: return "PWMCONF"; default: return "?"; }
}

static int mark;
static int fails;
static void check(int cond, const char *what) { printf("      %s %s\n", cond ? "OK   " : "ECHEC", what); if (!cond) fails++; }

// affiche les événements depuis la dernière marque et renvoie leur signature
static void show(const char *title, char *sig, size_t n)
{
    printf("\n--- %s\n", title);
    sig[0] = 0;
    for (int i = mark; i < nev; i++) {
        struct ev *e = &evs[i];
        char one[64];
        if (e->kind == EV_EN) {
            printf("      tour %-5d EN=%d (%s)\n", e->turn, e->en, e->en ? "driver coupe" : "driver actif");
            snprintf(one, sizeof one, "EN%d ", e->en);
        } else {
            printf("      tour %-5d %-10s = 0x%08X%s\n", e->turn, regname(e->reg), (unsigned)e->val,
                   e->crc_ok ? "" : "  <-- TRAME INVALIDE");
            if (e->reg == 0x22) snprintf(one, sizeof one, "VACTUAL:%s ", e->val ? "run" : "0");
            else if (e->reg == 0x00) snprintf(one, sizeof one, "GCONF:%s ", (e->val & 8) ? "fwd" : "back");
            else snprintf(one, sizeof one, "%s ", regname(e->reg));
        }
        strncat(sig, one, n - strlen(sig) - 1);
    }
    if (mark == nev) printf("      (aucune ecriture)\n");
}

// vérifs génériques sur les événements depuis la marque
static void generic_checks(int spread)
{
    int ok_crc = 1, one_per_turn = 1, gap_ok = 1;
    int last_turn = -1; uint32_t last_end = 0; int have_last = 0;
    for (int i = mark; i < nev; i++) {
        struct ev *e = &evs[i];
        if (e->kind != EV_WRITE) continue;
        if (!e->crc_ok) ok_crc = 0;
        if (e->turn == last_turn) one_per_turn = 0;
        if (have_last && (uint32_t)(e->t_start - last_end) < 2 * TICKS_PER_MS) gap_ok = 0;
        last_turn = e->turn; last_end = e->t_end; have_last = 1;
    }
    check(ok_crc && frame_err == 0, "toutes les trames UART sont valides (sync, adresse, CRC, bits start/stop)");
    if (spread) {
        check(one_per_turn, "au plus UNE ecriture TMC par tour de tache");
        check(gap_ok, "au moins 2 ms entre deux ecritures");
    }
}

int main(int argc, char **argv)
{
    int spread = (argc > 1 && !strcmp(argv[1], "nouveau"));
    char sig[1024];
    const char *START_F = "CHOPCONF IHOLD_IRUN PWMCONF GCONF:fwd EN0 VACTUAL:run ";
    const char *START_B = "CHOPCONF IHOLD_IRUN PWMCONF GCONF:back EN0 VACTUAL:run ";
    printf("===== firmware simule : %s =====\n", spread ? "CANDIDAT (configuration reecrite, etalee)" : "ORIGINAL (repo public)");

    // repos : filament présent (0), boutons relâchés (1), signaux carte au repos (1), bras au milieu (hall2)
    in_val[PIN_FIL] = 0; in_val[PIN_K1] = 1; in_val[PIN_K2] = 1; in_val[PIN_FS] = 1; in_val[PIN_BS] = 1;
    in_val[PIN_H2] = 1;
    buffer_init();

    mark = nev; run_ms(300);
    show("S1  demarrage : configuration initiale du driver", sig, sizeof sig);
    check(!strcmp(sig, "GCONF:back CHOPCONF IHOLD_IRUN PWMCONF VACTUAL:0 "), "sequence de configuration au boot inchangee");
    generic_checks(0);
    max_bytes_turn = 0;                      // le tour de configuration du boot (5 trames) n'est pas compté

    mark = nev; in_val[PIN_H2] = 0; in_val[PIN_H3] = 1; run_ms(400);
    show("S2  bras en position POUSSE : depart en avant", sig, sizeof sig);
    if (spread) check(!strcmp(sig, START_F), "configuration complete reecrite, EN abaisse seulement apres, puis VACTUAL");
    generic_checks(spread);
    { int w = nev; run_ms(1000); check(nev == w, "moteur en marche : plus aucune ecriture tant que rien ne change"); }

    mark = nev; in_val[PIN_H3] = 0; in_val[PIN_H2] = 1; run_ms(300);
    show("S3  bras au milieu : arret", sig, sizeof sig);
    check(!strcmp(sig, "VACTUAL:0 EN1 "), "arret immediat : VACTUAL=0 puis driver coupe");

    mark = nev; in_val[PIN_H2] = 0; in_val[PIN_H1] = 1; run_ms(400);
    show("S4  bras en position RECUL : depart en arriere", sig, sizeof sig);
    if (spread) check(!strcmp(sig, START_B), "configuration complete reecrite avant le depart en arriere");
    generic_checks(spread);

    mark = nev; in_val[PIN_H1] = 0; in_val[PIN_H3] = 1; run_ms(400);
    show("S5  inversion en marche : arriere -> avant", sig, sizeof sig);
    if (spread) check(!strcmp(sig, "VACTUAL:0 CHOPCONF IHOLD_IRUN PWMCONF GCONF:fwd EN0 VACTUAL:run "),
                      "stop avant inversion, puis configuration complete, puis depart");
    generic_checks(spread);

    mark = nev; in_val[PIN_H3] = 0; in_val[PIN_H2] = 1; run_ms(300);   // retour à l'arrêt
    mark = nev;
    if (spread) {
        in_val[PIN_H2] = 0; in_val[PIN_H3] = 1;
        for (int i = 0; i < 2; i++) { woke = 0; turn_no++; buffer_task(); now_t += 960; }
        in_val[PIN_H3] = 0; in_val[PIN_H2] = 1; run_ms(300);
        show("S6  demande retiree pendant l'armement (2 tours)", sig, sizeof sig);
        check(strstr(sig, "VACTUAL:run") == NULL && strstr(sig, "EN0") == NULL,
              "aucun mouvement : le driver n'est jamais active, VACTUAL jamais lance");
        check(out_val[PIN_EN] == 1, "driver coupe a la fin");

        mark = nev; in_val[PIN_H2] = 0; in_val[PIN_H3] = 1;
        woke = 0; turn_no++; buffer_task(); now_t += 960;
        in_val[PIN_H3] = 0; run_ms(400);                              // plus aucun hall
        show("S7  bras entre deux capteurs pendant l'armement", sig, sizeof sig);
        check(strstr(sig, "VACTUAL:run") != NULL, "l'armement va au bout : 'aucun hall' garde le sens vise");
        in_val[PIN_H2] = 1; run_ms(300);
    }

    mark = nev; in_val[PIN_K2] = 0; run_ms(900);
    show("S8a bouton AVANCE maintenu (mode manuel apres 0,5 s)", sig, sizeof sig);
    if (spread) check(!strcmp(sig, START_F), "le bouton passe aussi par la reecriture complete");
    else check(strstr(sig, "VACTUAL:run") != NULL, "le bouton lance le moteur");
    generic_checks(spread);
    mark = nev; in_val[PIN_K2] = 1; run_ms(300);
    show("S8b bouton relache", sig, sizeof sig);
    check(strstr(sig, "VACTUAL:0") && out_val[PIN_EN] == 1, "arret et driver coupe");

    mark = nev; in_val[PIN_BS] = 0; run_ms(500);
    show("S9a signal carte mere RECUL (actif bas)", sig, sizeof sig);
    if (spread) check(!strcmp(sig, START_B), "le signal carte mere passe aussi par la reecriture complete");
    else check(strstr(sig, "VACTUAL:run") != NULL, "le signal lance le moteur");
    mark = nev; in_val[PIN_BS] = 1; run_ms(300);
    show("S9b signal relache", sig, sizeof sig);
    check(strstr(sig, "VACTUAL:0") && out_val[PIN_EN] == 1, "arret et driver coupe");
    mark = nev; in_val[PIN_H2] = 0; in_val[PIN_H3] = 1; run_ms(500);
    show("S9c apres un recul manuel : auto-feed en pause (comportement d'origine)", sig, sizeof sig);
    check(nev == mark, "aucun depart automatique tant que la pause n'est pas levee");
    in_val[PIN_H3] = 0; in_val[PIN_H2] = 1;

    // lève la pause : un clic court sur KEY2 (comportement d'origine), puis plus de filament
    in_val[PIN_K2] = 0; run_ms(200); in_val[PIN_K2] = 1; run_ms(900);
    mark = nev; in_val[PIN_H2] = 0; in_val[PIN_H3] = 1; run_ms(400);
    show("S10a pause levee par un clic court : l'auto-feed repart", sig, sizeof sig);
    check(strstr(sig, "VACTUAL:run") != NULL, "depart en avant");
    mark = nev; in_val[PIN_FIL] = 1; run_ms(300);
    show("S10b plus de filament a l'entree", sig, sizeof sig);
    check(strstr(sig, "VACTUAL:0") && out_val[PIN_EN] == 1, "arret et driver coupe");

    printf("\n===== plus long tour de tache apres le boot : %d octets UART = %.1f ms a 9600 bauds =====\n",
           max_bytes_turn, max_bytes_turn * 10 * 1000.0 / 9600);
    if (spread) check(max_bytes_turn <= 8, "aucun tour ne depasse une trame (8,3 ms), sous les 25 ms de l'hote Klipper");
    printf("===== %s : %d verification(s) en echec =====\n", spread ? "CANDIDAT" : "ORIGINAL", fails);
    return fails ? 1 : 0;
}
