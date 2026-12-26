# Jamiro

Synthé polyphonique pour MPC standalone, par Yann.

**Jamiro est une recréation du synthé intégré au clavier Novation X-Station** (le moteur
« KS », partagé avec les KS4, KS5, KS Rack et K-Station). Il reprend la même architecture, les
mêmes menus et les mêmes valeurs 0..127 / -64..+63 que la machine : les patchs X-Station se
transposent paramètre par paramètre, et le convertisseur lit directement les banques `.syx`
de l'X-Station, comme la mise à jour « 100 New Sounds » et la banque Jamiroquai publiées par
Novation pour ce clavier.

Le nom « Jamiro » est un clin d'œil à cette banque. Jamiro n'est ni affilié à Novation ou à
Jamiroquai, ni approuvé par eux. X-Station et Novation sont des marques de Focusrite/Novation.
Le code est entièrement original, et aucun son ni échantillon de Novation n'y est copié.

Il faut MPC OS 3.10.1 ou plus récent. Activez les plugins externes dans
Preferences → Enhancements (Beta) → Enable Enhancements and External Plugin Support.

## Ce qu'il fait

- 8 voix, 3 oscillateurs par voix, avec bruit et ring-mod 1×2. Unisson jusqu'à 8 voix par note.
- Modes Mono, Mono AG (glide automatique en legato), Poly 1 et Poly 2. Portamento.
- 17 formes d'onde : sinus, triangle, dent de scie (avec « double saw » via le PW), pulse à
  largeur variable, 4 bruits, et 9 formes « échantillonnées » (orgue, clavecin, piano électrique,
  slap bass, Rhodes, tine, Wurly, Clavinet, basse analogique). Ces 9 formes sont recréées par
  synthèse additive : ce ne sont pas les échantillons d'origine.
- Sync osc 1 > 2, FM osc 2 > 3 avec son enveloppe AD.
- Filtre passe-bas, passe-bande ou passe-haut, 12 ou 24 dB, avec overdrive, Q normalise,
  suivi de clavier et modulation par enveloppe, LFO2, vélocité, molette et aftertouch.
- Enveloppes Amp et Mod (ADSR + vélocité). 2 LFO (10 formes, delay, sync au tempo, keysync, unipolaire).
- Arpégiateur interne calé sur le tempo de la MPC : Up, Down, Up-Down 1/2, Played, Random, Chord,
  1 à 4 octaves, gate, latch.
- Effets : distorsion, EQ tilt, chorus/phaser, delay stéréo (sync possible), reverb (6 tailles), pan + auto-pan.

## Programmes

Le plugin ne contient **aucun son de Novation**. Il propose `Init Program` et 6 sons originaux
(« Jamiro Saw Lead », « Sub Bass », « Warm Pad », « Funk Clav », « Arp Pulse », « FM Bell »).

**Pour retrouver les sons de l'X-Station**, copie des banques `.syx` dans le dossier
`Content/Banks/` du plugin sur ta carte SD :

```
VST2 Plugins/Yann - VST - Jamiro/Content/Banks/1 New Sounds.syx
VST2 Plugins/Yann - VST - Jamiro/Content/Banks/2 Jamiroquai.syx
```

Au démarrage, Jamiro convertit tous les programmes qu'il y trouve, dans l'ordre alphabétique
des fichiers : le 1er fichier donne les programmes 100 à 199, le 2e les programmes 200 à 299,
etc. Il accepte :
- les dumps de banque ou de programme de l'X-Station ;
- les dumps de programme ou de paire de programmes des KS4, KS5, KS Rack et K-Station.

Novation a publié pour l'X-Station la banque « 100 New Sounds » et une banque Jamiroquai, en
téléchargement pour les possesseurs du clavier. Récupère-les chez Novation : elles ne sont pas
distribuées avec Jamiro. Pour les sons connus, un ajustement de volume est appliqué
(`src/jamiro_trims.h`, qui ne contient que des sommes de contrôle et des nombres) pour que tout
sorte à un niveau comparable.

Ce sont des conversions, pas des copies exactes de la machine. Les courbes (temps d'enveloppe,
vitesses de LFO, profondeurs) ont été estimées, et quelques réglages X-Station ne sont pas
reproduits : patterns rythmiques de l'arpégiateur, LFO « one-shot », formes de LFO à motifs
(remplacées par S/H quantifié), ratio du delay, modulation de l'EQ.

Les sons d'arpèges et de percussions sont en général plus discrets. Quelques effets spéciaux
évoluent très lentement (LFO synchronisés sur 8 bars), par exemple « 188 Scratch Perverts ».

## Pages à l'écran (6)

| Page | Contrôles |
|---|---|
| OSC 1-2 | Onde, octave, demi-ton, cents, PW, PW←LFO2, pitch←LFO1, pitch←Mod env (osc 1 puis osc 2) |
| OSC 3 | Idem pour l'osc 3 ; FM 2>3 (niveau, enveloppe, attaque, decay) ; PW←Mod env ×3 ; Sync |
| MIXER | Niveaux osc 1/2/3, bruit, ring ; Mix level, Volume, Pan ; mode de voix, unisson, détune, portamento ; molette→vibrato, molette→filtre, aftertouch→filtre, bend |
| FILT/ENV | Cutoff, résonance, overdrive, key track ; env, LFO2, type, pente ; enveloppe Mod ; enveloppe Amp |
| LFO/ARP | LFO1 et LFO2 (onde, vitesse, delay, sync) ; arpégiateur ; vélocité Amp et Mod |
| FX | Mix chorus, envoi delay, envoi reverb, distorsion ; chorus ; delay ; reverb ; EQ |
| FX MENU (touche FX une 2e fois) | Compresseur X-Station (gain, seuil, ratio), compensation de la distorsion ; égaliseur 3 bandes et niveau de sortie ; Amp Retrig / Mod Retrig (redémarrage des enveloppes en Mono et Mono AG) |

Ces réglages n'ont pas de place à l'écran, mais ils sont sauvegardés, chargés par les programmes
et automatisables : VCO Drift, Q Normalise, Filt Velo, MW Filt LFO, AT Vibrato, AutoPan Dep/Rate,
LFO KeySync/Unipol, Arp Tempo (utilisé seulement si la MPC ne donne pas de tempo), et les
modulations de niveau du mixer (LFO1>O1, LFO2>O1, LFO2>O2, FMEnv>O3).

## CPU

Sur PC, le plugin prend 0,5 à 3 % selon le programme. Les sons les plus gourmands combinent
unisson, 3 oscillateurs, filtre 24 dB et chorus. Sur la MPC, compte plusieurs fois plus.
Évite d'empiler beaucoup d'instances de pads en unisson 8 sur une MPC 32 bits.

## Construire

Depuis le dossier du MPC Plugin SDK :

```
python tools/build.py plugins/Jamiro
python plugins/Jamiro/tools/make_skin.py      # seulement après avoir modifié ui.json
python tools/build.py plugins/Jamiro
python tools/package.py plugins/Jamiro
```

## Fichiers

- `src/Jamiro.cpp` : paramètres, voix, arpégiateur, chaîne d'effets, programmes originaux.
- `src/jamiro_dsp.h` : courbes, oscillateurs, tables d'ondes, LFO, effets.
- `src/ks_import.h` : lecture des banques `.syx` KS/X-Station dans `Content/Banks/`.
- `src/jamiro_trims.h` : ajustements de volume (sommes de contrôle + dB).
- `ui.json` : pages de l'écran tactile ; `skins/` : skin généré par `tools/make_skin.py`.
- `art/jamiro_bg_public.png` : fond de l'écran (création originale).

Licence : MIT, code original. La reverb est un réseau Schroeder/Moorer classique (domaine public).
Le suréchantillonnage 4x (filtres demi-bande IIR polyphase) suit la méthode de la bibliothèque
HIIR de Laurent de Soras (licence WTFPL) ; les coefficients ont été calculés pour Jamiro.

## Version 1.1

- Overdrive et Distortion calculés en suréchantillonnage 4x : plus d'aliasing métallique dans les
  aigus quand on pousse le drive (basses heavy, electro, reese / DNB).
- Compensation de niveau automatique : le volume reste le même du réglage 0 au réglage 127.
- 1.1.1 : plus de grésillement quand on tourne Overdrive ou Distortion (bouton lissé, l'effet
  arrive en fondu sur les premiers crans) ; l'Overdrive à 127 n'est plus beaucoup moins fort
  qu'à 0 ; une nouvelle note ne démarre plus trop bas.
- 1.1.2 : Distortion refaite comme une pédale de basse : même grain du début à la fin de la
  note (elle ne dépend plus du volume), 20 % de son clair gardé pour le corps, drive moins
  extrême et filtre de tonalité (18 kHz → 6 kHz) contre le sifflement dans les aigus.
- 1.1.3 : plus de notes bloquées en Mono / Mono AG.
- 1.1.4 : l'Overdrive est de nouveau AVANT le filtre, comme sur la X-Station et en 1.0.6.
  De la 1.0.7 à la 1.1.3, il était après le filtre : les basses filtrées devenaient des ondes
  carrées avec un grésillement aigu permanent (jusqu'à 10 kHz) sur les notes graves, même
  filtre fermé (ex. 119 « Old Funk Bass », et les ~100 patchs des banques qui utilisent
  l'Overdrive). Gardés : suréchantillonnage 4x, bouton lissé, volume compensé (compensation
  rapide au début de la note, lente ensuite, pour ne pas onduler sur les graves). Nouveau
  filtre anti-DC à 5 Hz en sortie : les ondes pulse très étroites créaient un fort décalage
  continu (« poc » en début/fin de note, marge perdue). Volume de 14 patchs réajusté pour
  rester comme en 1.1.3.
- 1.1.5 (retirée) : le Sinus des banques était descendu d'une octave. C'était une erreur,
  annulée en 1.2.0 : la vraie cause était la largeur d'impulsion (voir ci-dessous).
- 1.2.0 : moteur recalé sur une vraie X-Station. 63 sons de test (une seule chose changée à
  la fois) ont été envoyés à la machine et enregistrés automatiquement, puis comparés au
  plugin (outils dans tools/ : make_test_bank.py, record_xstation_tests.py, render_tests.py,
  compare_tests.py, filter_response.py).
  - Largeur d'impulsion (PW) : sur la X-Station elle agit sur TOUTES les ondes (scie, sinus,
    triangle, Ana Bass, orgue...), pas seulement le carré : l'onde est ajoutée à elle-même
    décalée. PW 63 = une octave plus haut (c'est ce qui faisait « Angry Bass » une octave
    trop bas dans le plugin). Le carré étroit a aussi la bonne largeur.
  - Les 3 oscillateurs démarrent ensemble à chaque note (plus d'attaque molle de 100-200 ms
    sur les sons à oscillateurs désaccordés).
  - Résonance : bosse large et forte comme la machine (+17 dB à 100, presque sifflante à
    127) ; Q Normalise baisse les graves comme sur la machine (-11 dB au maximum).
  - Overdrive et Distortion : même grain que la machine (carré net au maximum) et le volume
    monte avec le réglage comme sur la machine (Overdrive +7 dB, Distortion +10 dB au max) ;
    plus de démarrage lent ni de baisse de volume sur la Distortion.
  - LFO : vitesses (3,3 Hz à 64, 26 Hz à 100), profondeur du vibrato et du LFO de filtre
    mesurées sur la machine. Attaque d'enveloppe un peu plus lente (comme la machine).
  - Les profondeurs d'enveloppe de hauteur et de molette ne sont pas encore mesurées.
- 1.3.0 : l'étage d'effets propre à la X-Station, mesuré sur la machine (plus de 200 mesures
  envoyées automatiquement à la X-Station et enregistrées) :
  - Compresseur X-Station (gain, seuil, ratio) avant la Distortion. C'est lui qui donne la
    grosse saturation d'« Angry Bass » (+17,5 dB avant la Distortion). Gain 0 = éteint ;
    ratio 64 = pas de gain du tout (50 sons des banques) ; ratio sous 44 = vraie compression.
  - Compensation de la Distortion (la machine baisse le son distordu : 0 = +20 dB, 127 = à
    peine plus fort que le son clair), niveau de sortie (1 dB par pas) et égaliseur 3 bandes
    (graves ~200 Hz, médiums ~2 kHz, aigus ~5 kHz, ±11 dB). Lus dans les banques .syx.
  - L'ancien « EQ » du K-Station ne fait rien sur la X-Station : il est neutre pour les
    banques X-Station (il assombrissait ou amincissait certains sons).
  - Niveau de voix (octet 125) : +1 dB par pas comme la machine (au lieu de 0,3 dB).
  - Chorus et phaser : envoi (le son direct reste plein) au lieu de baisser le volume.
  - Delay : écho numérique propre, aussi fort que le son direct à l'envoi 127, chaque
    répétition = feedback/128 ; temps inchangés (déjà justes).
  - Reverb : durées et niveaux des 6 types et de « Decay » recalés sur la machine.
  - Modulation en anneau : plus de fuite d'oscillateur avec les ondes pulse étroites (Electro
    Bass), niveau recalé.
  - Volume de chaque preset des deux banques recalé sur la X-Station (200 presets enregistrés) :
    90 % à ±1 dB des écarts de la machine. Une note seule ne touche plus le limiteur de sortie
    (en 1.2.0 presque tous les sons étaient écrasés par ce limiteur).
  - Nouveaux réglages ajoutés à la fin (Comp Gain, Dist Comp, Out Level, EQ Bass/Mid/Treble,
    Comp Thresh, Comp Ratio) : pas encore sur l'écran, lus depuis les banques.
  - Reste différent : le chorus au maximum (un peu moins fort que la machine) ; la
    modulation en anneau n'a pas exactement le même équilibre d'harmoniques.
- 1.3.1 : modes de voix et page « FX MENU ».
  - Mono / Mono AG : quand on joue une note en gardant la précédente enfoncée, les
    enveloppes redémarrent ou non selon le réglage du preset (octet 80 des banques : bit 1 =
    enveloppe d'ampli, bit 2 = enveloppe de modulation), en Mono comme en Mono AG, comme sur
    la X-Station (mesuré). Avant, Mono AG ne redémarrait jamais : la 2e note était étouffée.
    Nouveaux réglages Amp Retrig / Mod Retrig (AUTO = comportement d'avant pour les sons
    « Jamiro », OFF, ON).
  - Portamento recalé sur la machine (90 ms à 60, 320 ms à 80) ; il était 2,5 à 3,5 fois trop
    lent au milieu. « Jamiro Saw Lead » garde exactement son glissé (réglage passé à 58).
    Attention : un projet déjà enregistré avec du portamento glissera plus vite.
  - Nouvelle page FX MENU (appuyer deux fois sur la touche FX) : Comp Gain, Comp Thresh,
    Comp Ratio, Dist Comp, EQ Bass / Mid / Treble, Out Level, Amp Retrig, Mod Retrig.
    Les autres pages ne changent pas.
- 1.3.2 : les boutons ± (-64..+63 : O1/O2/O3 LFO1, MW Vibrato, Chorus Fdbk, PW, Pan, EQ...)
  affichent 0 au milieu au lieu de -1, et le son n'est plus décalé d'un demi-cran à cette
  position. Tous les réglages 0..127 et ± avancent par crans entiers, comme la X-Station.
  Les projets enregistrés gardent leurs valeurs.
- 1.4.0 : nouvelle série de mesures sur une vraie X-Station (6 décembre 2026).
  - **FM 2>3** recalée : l'indice de modulation croît comme le carré du réglage (1 cycle à 64,
    4 cycles à 127, pareil sur toutes les notes), l'osc 3 démarre 1/8 de cycle après l'osc 2,
    et le modulateur est toujours doux (sinus à la phase de l'osc 2), comme sur la machine. Avant,
    la FM était 2 à 6 fois trop terne aux réglages forts, et un carré sur l'osc 2 donnait des
    aigus durs et métalliques dès FM 50-60.
  - **Enveloppe de filtre** recalée : presque rien sous +16, +1 octave à +32, +2,4 à +40, +3,7
    à +48 (avant : 4 octaves dès +32). C'était le côté trop aigu et métallique de sons comme
    « Legato Lead ».
  - Le filtre suit les enveloppes et les LFO échantillon par échantillon (balayages plus lisses),
    et le sustain glisse au lieu de sauter quand on tourne le bouton.
  - Petit effet d'espace en sortie : 6 réflexions courtes et sombres, chacune d'un seul côté,
    qui élargissent un peu l'image (même un son mono).
  - Vérifiés fidèles à la machine : couleur générale (à ~1,5 dB de 250 Hz à 11 kHz), filtre
    passe-haut avec et sans résonance, ring sur dent de scie / carré / triangle, distortion faible.
  - Encore différents : FM avec un carré comme modulateur (la machine reste un peu plus
    brillante), temps et formes des enveloppes (pas encore mesurés), Wobble Bass (overdrive +
    forte résonance, compresseur réglé fort), chorus au maximum, niveau de plusieurs presets.
  - **Attention : les projets existants qui utilisent la FM ou l'enveloppe de filtre sonnent
    différemment** (filtres plus fermés sur les petits réglages d'enveloppe, FM plus riche).
    Les paramètres, eux, n'ont pas changé : tout se recharge sans erreur.
- 1.4.1 : nouvelle disposition des pages, façon X-Station, et un bouton Pitch.
  - **Touche OSC** : un appui passe de OSC 1 à OSC 2 puis OSC 3 (comme la touche OSCILLATOR
    de la X-Station). Chaque page a la même disposition : Wave, Octave, Semi, Cent / LFO1,
    ModEnv, PW LFO2, Level / PW, PW Env, puis VCO Drift (OSC 1), Noise et Ring (OSC 2) ou
    Osc Sync (OSC 3). OSC 1 a aussi Voice Mode, Unison, Uni Detune et Portamento ; OSC 3 la FM.
  - **Bouton Pitch** (page LFO/ARP) : -12 à +12 demi-tons, comme la molette de pitch mais il
    reste où on le laisse, et s'ajoute à la molette. À côté, GLIDE (continu, glisse en 60 ms)
    ou SEMI (saute de demi-ton en demi-ton), au toucher. Près d'un demi-ton entier, il s'y cale.
  - **FILT/ENV** : Filt LFO2 rejoint la ligne 2 ; Filter Type (LP/BP/HP) et Slope (12/24 dB)
    sont l'un au-dessus de l'autre, au toucher seulement.
  - Amp Velo et AT Filter passent sur FX MENU ; MW Filt LFO sur MIXER.
  - Uni Detune agit tout de suite sur les notes tenues (avant : seulement à la note suivante).
  - VCO Drift plus marqué (jusqu'à 0,7 demi-ton, courbe douce sur les petits réglages).
  - Deux nouveaux réglages ajoutés en fin de liste (Pitch, Pitch Mode) : les projets et les
    sons enregistrés gardent leurs valeurs.
- 1.4.2 : finitions de qualité, rien d'ajouté (même réglages, mêmes pages, mêmes formes d'onde).
  - **Synchro** : le redémarrage de l'oscillateur 2 est maintenant anti-repliement (polyBLEP sur
    chaque saut, au bon instant) : moins de sifflements quand on balaie la synchro dans les aigus.
    Avec Osc Sync, les oscillateurs sonnent un échantillon plus tard (22 µs).
  - **FM 2>3** : l'anti-repliement des fronts de la dent de scie et du carré suit la vraie vitesse
    de la phase modulée : la FM forte est bien moins métallique sur ces formes d'onde (environ
    -15 dB de repliement). Avec une sinusoïde comme porteuse, rien ne change.
  - **Modulations** : hauteur, PW, niveaux des oscillateurs et index de FM glissent d'un point de
    contrôle au suivant à chaque échantillon au lieu d'avancer par paliers de 16 (plus de grain
    sur les LFO rapides et les enveloppes de modulation). Le filtre garde sa rampe.
  - **DC** : un passe-haut à ~4 Hz par voix retire le DC des pulses étroits avant l'overdrive et
    le filtre. Les sons qui mêlent pulse étroit et overdrive changent un peu (overdrive symétrique,
    plus de marge, jusqu'à +4 dB sur Bright Lead).
  - **Compresseur** : log et puissance remplacés par des versions rapides (écart < 0,01 dB).
- 1.4.3 : deux corrections sur Ring Level et Noise Level, rien d'autre ne change.
  - **Ring Level / Noise Level** : les deux boutons sont lissés (~25 ms) : plus de grésillement
    (zipper) quand on les tourne.
  - **Ring** : le produit des oscillateurs 1 et 2 est calculé à 2x la fréquence d'échantillonnage
    (filtres demi-bande) : plus de petits tics ni de sifflements repliés sur les accords. Même
    niveau, même caractère. Ring à 0 : le son est exactement le même qu'en 1.4.2.
- 1.4.4 : plus de craquements quand on tourne les boutons. Boutons immobiles et voix libres : même son qu'en 1.4.3.
  - **Filtre** : Cutoff, Resonance, Q Normalise, Key Track, Filt Env et Filt LFO2 glissent (20 ms) au
    lieu d'avancer par marches (environ 20 dB de craquements en moins). Pareil pour les niveaux des
    oscillateurs, PW et FM.
  - **Notes** : quand les 8 voix sont prises (long release), la nouvelle note passe de l'ancien niveau
    au nouveau en 3 ms : plus de claquement (20 dB de moins).
  - **Effets** : Mix Level, Comp Gain, Out Level, Pan, auto-pan, EQ et les envois glissent aussi.
  - **CPU** : réglages recalculés seulement quand un bouton ou le tempo bouge, réverbe arrêtée quand
    son envoi est à 0. Sur PC, environ 10 à 25 % de moins selon le son ; pas mesuré sur la MPC.
    Si on monte Reverb Send pendant une note, la réverbe part de zéro.
- 1.4.5 : deux corrections de plus, trouvées en testant 400 séances de jeu au hasard.
  - **Arpégiateur** : allumer Arp On en tenant des touches laissait la note bloquée pour toujours. Les
    touches tenues passent maintenant dans l'arpégiateur.
  - **Interrupteurs** : Filter Type, Slope, Chorus/Phaser et Reverb Type changés pendant une note ne
    claquent plus (fondu très court). Changer de type de réverbe vide la pièce précédente.
- Mêmes paramètres qu'en 1.0 : banques et projets se rechargent à l'identique.
- CPU : un peu plus quand Overdrive ou Distortion sont au-dessus de 0 (rien de changé à 0).

