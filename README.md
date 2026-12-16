Rendu du jalon 2
objectif:
remplacer le filtre de kalman par un autre filtre + fonctionnement auto-équilibré

Nous avons trouvé deux versions viables pour remplacer Kalman

Le filtre complémentaire :
c'est une alternative plus simple et plus rapide que le filtre de Kalman, car il combine le gyroscope et l’accéléromètre avec un coefficient fixe, sans calculer les incertitudes des capteurs.

Le filtre de Mahony :
c'est une alternative au filtre de Kalman qui utilise les trois axes du gyroscope et de l’accéléromètre pour estimer l’orientation du robot à l’aide de quaternions, c’est-à-dire quatre valeurs mathématiques permettant de représenter les rotations en 3D, avec une correction par rétroaction et des calculs généralement moins complexes.
