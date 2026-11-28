# Greifer v2.1: Robonine-Parallelgreifer, verkleinert, mit langen Klingenfingern

Basis ist der Robonine SO-ARM100/101 Parallel Gripper (github.com/roboninecom/SO-ARM100-101-Parallel-Gripper).
Neu sind die Backen, der Rahmen, die Zahnstangen und die Stangen. Zahnrad, Nägel, Lager und Servo bleiben original. Als Halter dient `Halter_ohne_Kamera`: der Robonine-Kamerahalter mit abgeschnittenem Kameraarm. Der Rahmen um den Servo bleibt, an der Kabelseite schließt ihn eine kurze Wand, und die 16 mm breite Kabelöffnung bleibt wie im Original. Die Kamera, ihr Distanzstück und die zugehörigen Schrauben entfallen.

## Eckdaten
| | Original | v2.1 |
|---|---|---|
| Rahmenbreite | 128 mm | 78 mm |
| Öffnung | 84 mm | 34 mm (17 mm je Backe) |
| Stangen (Ø 6 mm) | 2 × 125 mm | 2 × 75 mm |
| Fingerlänge ab Fuß | 80 mm | 136 mm, Kontaktzone ca. 85–110 mm vor den Stangen |
| Volumen einer Backe | 13,3 cm³ | 30 cm³ |

Das Volumen ist das des massiven CAD-Körpers. Ich schätze, dass der Greifer durch die längeren Finger insgesamt **etwa 15–20 g schwerer** wird als das Original (170 g). Der kürzere Rahmen gleicht davon nur einen kleinen Teil aus.

## Form
- Jeder Finger endet in einer **Bugspitze**: Die Außenseite fällt unter 45° ab, oben und unten läuft die Spitze schmal zu. Die Innenseite bleibt bis vorne eben.
- Alle Längskanten haben Fasen (außen 4 mm, innen 1 mm), damit Blätter seitlich abgleiten.
- Der Hals hat Erleichterungsfenster, die beim Druck senkrecht stehen.

## Backen drucken
- Die STL-Dateien sind schon richtig ausgerichtet: **Innenseite nach oben**, Außenseite auf dem Bett, wie beim Robonine-Original. Schlitz, Nut und Filzvertiefung sind nach oben offen und brauchen keine Stützen. Die Fasen an der Außenseite haben 45° und lassen sich ohne Stützen drucken. Kleine Stützen braucht nur der Fuß, wie beim Original.
- Die Bohrungsgröße wählst du wie beim Original über die Testplatte (`Backe_R/L_D6.0` bis `D6.3`).
- **Pause für die Magnete:** Die Taschen liegen in 6,05 bis 8,85 mm Höhe. Setze die Pause **vor die Schicht, die bei ca. 8,8–9,0 mm beginnt**, also vor die erste Schicht, die die Taschen abdeckt, und prüfe das in der Slicer-Vorschau. Pro Backe kommen 2 Magnete 6 × 2,6 mm hinein, die Polung ist egal.
- Toleranzen: Schlitz 0,6 mm (Klinge 0,4 mm), Magnettasche Ø 6,2 × 2,8 mm. Nach dem ersten Druck passe ich das bei Bedarf an.

## Klinge
- Vom hinteren Ende der 9-mm-Abbrechklinge (dem Ende mit Loch) ein 23 mm langes Stück abbrechen.
- Von oben bzw. von der Greifspalt-Seite einschieben, Rücken voraus, die schräge Bruchkante Richtung Spitze. Der Magnet zieht die Klinge an die Rückwand.
- Die Klinge steht 2 mm über und läuft im geschlossenen Zustand in die Nut der Gegenbacke (Bypass-Schnitt).

## Filz
- Die Vertiefung misst 10 × 25 mm, ist **1,5 mm tief** und liegt oberhalb der Klinge. Der weiche 3-mm-Filz steht 1,5 mm vor.

## Servo und ROS
- Den bisherigen Greifer-Servo weiterverwenden, ID 6 behalten und das Drehmomentlimit niedrig halten (Robonine empfiehlt 500). Die Endlagen neu kalibrieren.
- Längere Finger hebeln stärker an den Stangenbohrungen. Spiel in der Bohrung wirkt sich an der Spitze etwa siebenfach aus, deshalb die Bohrung möglichst knapp wählen.
- Für das ROS-Team: Der Greifer ist ein Schiebegelenk mit 0–17 mm je Backe. Der TCP liegt jetzt etwa 100 mm vor den Stangen.
