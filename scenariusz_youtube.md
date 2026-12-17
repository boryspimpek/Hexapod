# Scenariusz filmu: symulator robota kroczącego S9-404

Szacowany czas: ok. 10–12 minut.
Oznaczenia: **[EKRAN]** to co pokazać, *Narracja* to tekst do przeczytania.
Narrację można skracać, każdy blok jest samodzielny.

---

## 1. Wstęp (0:00–0:45)

**[EKRAN]** Robot w widoku 3D, kamera powoli obraca się wokół niego. Może krótkie ujęcie prawdziwego robota.

*Narracja:*
Cześć! W tym filmie pokażę Wam symulator mojego czteronożnego robota kroczącego. To program, który działa w zwykłej przeglądarce i pozwala sterować robotem, zanim w ogóle włączę zasilanie serw. Mogę tu sprawdzić chód, ustawić postawę, przechylić korpus, ułożyć własne pozy i całe sekwencje ruchów, a na koniec jednym przełącznikiem sprawić, że prawdziwy robot zrobi dokładnie to samo, co widać na ekranie.

Pójdziemy od ogółu do szczegółów: najpierw układ ekranu, potem sterowanie i chodzenie, postawy, ruchy korpusu, stabilność, a na końcu tryb póz i sterowanie prawdziwym robotem.

---

## 2. Układ ekranu (0:45–2:00)

**[EKRAN]** Cały ekran, kursor wskazuje kolejne obszary.

*Narracja:*
Zacznijmy od tego, co widać na ekranie.

Na środku jest model robota w 3D. To ten sam model, który zaprojektowałem w programie CAD, więc wygląda jak prawdziwy robot. Myszką obracam widok, kółkiem przybliżam. Kamera domyślnie startuje zza robota, więc „do przodu” to zawsze kierunek od nas.

**[EKRAN]** Wskaż górny pasek.

Na górze jest pasek z przełącznikiem trybu. **Drive** to chodzenie, czyli sterowanie padem albo klawiaturą. **Pose** to tryb, w którym ustawiam nogi ręcznie i układam pozy. Obok widać stan połączenia z serwerem, z padem i z robotem.

**[EKRAN]** Wskaż lewy panel.

Po lewej jest biblioteka: szybkie pozy, zapisane sekwencje, edytor sekwencji i lista wszystkich póz.

**[EKRAN]** Wskaż prawy panel.

Po prawej są ustawienia aktualnego trybu. W trybie chodzenia to postawa, parametry chodu, wykres stabilności i kąty stawów.

**[EKRAN]** Kliknij przyciski chowania paneli.

Oba panele można schować, kiedy chcę mieć więcej miejsca na sam podgląd. Karty da się zwijać, a program to zapamiętuje.

**[EKRAN]** Wskaż linię pod widokiem.

Pod widokiem jest pasek telemetrii: aktualny chód, faza kroku, długość kroku, zapas stabilności, które stopy stoją na ziemi, czy któreś serwo jest na granicy zakresu, wysokość, przechył, pochylenie, kierunek i pozycja robota.

Kolory wszędzie znaczą to samo: zielony jest dobrze, żółty blisko granicy, czerwony za granicą. Niebieskim jest zaznaczone to, co wybrane albo co można ruszyć.

---

## 3. Widoki i podgląd (2:00–2:45)

**[EKRAN]** Przełączaj kolejno 3D / 3D + 2D / 2D.

*Narracja:*
Nad podglądem wybieram widok: sam 3D, 3D z małym rzutem z góry albo sam rzut z góry. Widok 2D przyda się za chwilę, kiedy będziemy mówić o stabilności.

**[EKRAN]** Przejdź kawałek robotem, wyłącz i włącz „Follow robot”, potem „Reset position”.

Opcja **Follow robot** sprawia, że kamera jedzie za robotem. Kiedy ją wyłączę, robot po prostu odchodzi w głąb siatki. **Reset position** przenosi go z powrotem na środek i ustawia przodem.

---

## 4. Sterowanie: panel Controls (2:45–3:45)

**[EKRAN]** Kliknij chip „Controls” na górnym pasku, rozwija się rysunek pada.

*Narracja:*
Zanim zaczniemy jeździć, pokażę jedną z wygodniejszych rzeczy. Jak kliknę na pad na górnym pasku, rozwija się rysunek kontrolera z opisem każdego przycisku. I to nie jest statyczna ściągawka. Jak wcisnę coś na padzie, odpowiedni przycisk i jego opis się podświetlają.

**[EKRAN]** Pokaż wciskanie gałek i przycisków, potem przytrzymaj R1.

Lewa gałka to chodzenie, prawa to skręcanie. Krzyżak góra-dół zmienia wysokość, lewo-prawo zmienia postawę. A kiedy przytrzymam R1, opis gałek się zmienia, bo wtedy sterują korpusem. Do tego wrócimy.

**[EKRAN]** Wskaż cztery przyciski □ ✕ ○ △ i listę akcji.

Cztery przyciski z prawej strony mogę sam przypisać. Pod każdy można podpiąć dowolną zapisaną pozę albo sekwencję albo zmianę chodu. Domyślnie kwadrat to pozycja wyjściowa, a krzyżyk przełącza chód.

Kto nie ma pada, może wszystko zrobić klawiaturą: WASD to chodzenie, strzałki skręt i wysokość, Shift zamiast R1. W prawym dolnym rogu podglądu cały czas widać, co jest wciśnięte.

---

## 5. Chodzenie (3:45–5:15)

**[EKRAN]** Zamknij panel Controls. Lewa gałka do przodu, potem w bok, po skosie, do tyłu.

*Narracja:*
No to ruszamy. Lewą gałką idę do przodu... w bok... po skosie... i do tyłu. Im mocniej wychylę gałkę, tym szybciej idzie robot. Robot rusza i zatrzymuje się płynnie, a nie skokowo.

**[EKRAN]** Prawa gałka: obrót w miejscu, potem obrót w trakcie marszu.

Prawą gałką obracam robota w miejscu. Mogę też łączyć obie gałki i chodzić po łuku. Kierunek „do przodu” zawsze liczy się względem tego, gdzie robot aktualnie patrzy.

**[EKRAN]** Zmień chód przyciskiem ✕ albo w karcie Gait. Pokaż oba chody.

Robot ma dwa chody. **Trot**, czyli kłus: nogi pracują parami po przekątnej, jest szybki i dynamiczny. I **crawl**, czyli chód pełzający: unosi tylko jedną nogę naraz, a pozostałe trzy cały czas stoją. Jest wolniejszy, ale dużo stabilniejszy.

Kiedy zmieniam chód w trakcie marszu, robot najpierw się spokojnie zatrzymuje, a dopiero potem rusza nowym chodem.

**[EKRAN]** Karta Gait po prawej: przesuwaj suwaki prędkości, długości i wysokości kroku.

W karcie **Gait** ustawiam na żywo prędkość chodu, długość kroku, wysokość podnoszenia stopy i kąt skrętu. Widać od razu, jak zmienia się ruch.

**[EKRAN]** Pokaż pole „Step” w telemetrii, idąc w bok lub skręcając.

Jedna ciekawa rzecz: długość kroku to wartość maksymalna. Kiedy noga fizycznie nie sięgnie tak daleko, na przykład przy chodzeniu w bok albo przy skręcie, robot sam skraca krok. Rzeczywistą długość kroku widać na dole w telemetrii w polu **Step**.

**[EKRAN]** Kliknij „Reset gait”.

A **Reset gait** przywraca ustawienia fabryczne.

---

## 6. Postawy i wysokość (5:15–6:30)

**[EKRAN]** Karta Stance: przełącz Low → Normal → High. Najlepiej z widokiem z boku.

*Narracja:*
Teraz postawa. Robot ma trzy postawy: **Low**, **Normal** i **High**. Każda ma swoją wysokość korpusu i swoje rozstawienie stóp. Przełączam je w karcie Stance albo krzyżakiem w lewo i w prawo.

Zwróćcie uwagę, jak robot zmienia postawę. Nie przesuwa wszystkich stóp naraz po podłodze, tylko przestawia nogi po kolei, jedna po drugiej, a korpus odchyla się od nogi, która jest w powietrzu, żeby się nie przewrócić. Wygląda to trochę jak zwierzę, które poprawia sobie pozycję.

**[EKRAN]** Krzyżak góra/dół kilka razy.

Krzyżakiem w górę i w dół zmieniam samą wysokość, krok po kroku, jedno wciśnięcie to jeden stopień.

**[EKRAN]** Przesuń suwaki wysokości i rozstawu stóp, kliknij Save.

Pod przyciskami są suwaki, którymi mogę dopracować postawę: wysokość i to, jak daleko do przodu i na boki stoją stopy. Jak mi się spodoba, klikam **Save** i mam to jako nową postawę.

**[EKRAN]** Obniż robota maksymalnie, aż położy się na brzuchu.

Jak opuszczę korpus do samego końca, robot po prostu kładzie się na brzuchu, a podłoga nie przenika przez model.

---

## 7. Ruchy korpusu (6:30–7:45)

**[EKRAN]** Przytrzymaj R1 i prawą gałkę: korpus przesuwa się przód/tył, lewo/prawo.

*Narracja:*
Teraz moja ulubiona część, czyli ruchy samego korpusu. Kiedy trzymam R1, prawa gałka przesuwa korpus do przodu, do tyłu i na boki, a stopy stoją w miejscu. Puszczam R1 i korpus wraca na środek.

**[EKRAN]** R1 + lewa gałka: przechył na boki i pochylenie przód/tył. Pokaż Roll i Pitch w telemetrii.

Lewa gałka z R1 przechyla korpus. W prawo i w lewo to przechył, do przodu i do tyłu to pochylenie. Kąty widać na dole w telemetrii jako **Roll** i **Pitch**.

**[EKRAN]** Obie gałki naraz, robot „tańczy”, korpus kręci kółka.

Obie gałki mogę używać jednocześnie, więc robot może pochylać się i przesuwać naraz. Stopy przez cały czas stoją dokładnie w tym samym miejscu na podłodze, a ruszają się tylko stawy.

**[EKRAN]** Przesuń mocno, aż część nogi zrobi się czerwona.

Jak przesadzę, część nogi robi się na czerwono. To znaczy, że serwo doszło do końca swojego zakresu i noga nie może już pójść dalej. Mały niebieski krzyżyk pokazuje, gdzie stopa powinna być.

**[EKRAN]** Przesuwanie korpusu w trakcie chodzenia.

Przesunięcie korpusu działa też w trakcie chodzenia.

---

## 8. Stabilność i środek ciężkości (7:45–9:00)

**[EKRAN]** Włącz widok 3D + 2D lub 2D, zaznaczone „Support / CoM”. Chód crawl, idź powoli.

*Narracja:*
Teraz coś bardziej technicznego, ale bardzo widocznego. Robot na czterech nogach, który unosi jedną z nich, stoi na trzech. A trzy stopy tworzą trójkąt i środek ciężkości musi być nad tym trójkątem, inaczej robot się przewróci.

W rzucie z góry widać ten trójkąt podparcia i punkt, czyli środek ciężkości. Zielony znaczy, że jest stabilnie. Żółty, że zapas jest mały. Czerwony, że środek ciężkości jest poza podparciem.

**[EKRAN]** Pokaż, jak korpus się kołysze w crawlu, przerywany obszar planu.

Popatrzcie na korpus w chodzie pełzającym. Cały czas lekko się kołysze. To nie jest błąd, tylko zaplanowany ruch: zanim noga oderwie się od ziemi, robot przesuwa ciało nad pozostałe trzy nogi. Przerywaną linią widać obszar, w którym środek ciężkości musi się zmieścić, i cel, do którego robot go przesuwa.

**[EKRAN]** Karta Stability, wykres.

W karcie **Stability** jest wykres zapasu stabilności w trakcie cyklu kroku i podsumowanie, ile wynosił najgorszy moment. Dzięki temu od razu widzę, czy zmiana kroku albo postawy pogorszyła stabilność.

**[EKRAN]** Pole „Contact” i „CoM margin” w telemetrii.

W telemetrii widać też na żywo, które stopy stoją na ziemi i jaki jest aktualny zapas.

*(Uczciwie dodać:)* Symulator pokazuje geometrię ruchu, nie fizykę. Nie ma tu tarcia, poślizgu ani bezwładności. Więc to bardzo dobra wskazówka, ale ostatecznym testem i tak zostaje prawdziwa podłoga.

---

## 9. Tryb Pose: ręczne ustawianie nóg (9:00–10:15)

**[EKRAN]** Przełącz na Pose. Prawy panel zmienia się na suwaki.

*Narracja:*
Przełączam się w tryb **Pose**. Tu nie chodzę, tylko ustawiam robota ręcznie.

**[EKRAN]** Suwaki XYZ jednej nogi.

Każda noga ma suwaki. Mogę ustawiać położenie stopy w milimetrach, przód-tył, na boki, góra-dół, a program sam przelicza kąty serw.

**[EKRAN]** Przełącz na „Angles”.

Albo mogę przełączyć się na kąty i ruszać każdym serwem osobno.

**[EKRAN]** Opcja Link: L↔R, F↔R, all 4.

Opcja **Link** łączy nogi: lewą z prawą, przód z tyłem albo wszystkie cztery, więc nie muszę ustawiać każdej osobno.

**[EKRAN]** Karta All legs.

A karta **All legs** przesuwa wszystkie stopy naraz.

---

## 10. Pozy i sekwencje (10:15–11:15)

**[EKRAN]** Lewy panel: wpisz nazwę, Save current.

*Narracja:*
Ustawioną pozę mogę zapisać pod nazwą w bibliotece.

**[EKRAN]** Szybkie pozy: kliknij kilka.

Na górze są **szybkie pozy**, czyli skróty do ulubionych. Klikam i robot płynnie przechodzi do tej pozy. Czas przejścia ustawiam w polu Transition.

**[EKRAN]** Odtwórz sekwencję „hello”, potem „lie down” i „get up”.

Z póz układam **sekwencje**. To po prostu lista póz z czasami, odtwarzana po kolei. Tu mam na przykład „hello”, czyli robot macha nogą... „lie down”, czyli kładzie się... i „get up”, czyli wstaje.

**[EKRAN]** Edytor sekwencji: dodaj krok, zmień czas, Play, Save.

W edytorze dodaję kroki, wybieram pozę i czas każdego kroku i od razu mogę to odtworzyć.

**[EKRAN]** Wróć do Drive, naciśnij przycisk na padzie z przypisaną sekwencją. Pokaż ■ Stop.

Pamiętacie przypisywanie przycisków? Jak podepnę sekwencję pod przycisk na padzie, mogę ją wywołać w trakcie chodzenia. Robot kończy krok, wykonuje ruch i zostaje w ostatniej pozie. W tym czasie reszta sterowania jest zablokowana, żeby nic się nie pomieszało. Ten sam przycisk albo **■ Stop** zatrzymuje ruch w miejscu, a kolejne wciśnięcie najpierw wraca robota do pozycji wyjściowej. Ruszenie gałką sprawia, że robot sam wraca do postawy i idzie dalej.

---

## 11. Sterowanie prawdziwym robotem (11:15–12:15)

**[EKRAN]** Ujęcie: ekran plus prawdziwy robot obok. Włącz przełącznik Robot → LIVE, widać czerwoną ramkę.

*Narracja:*
I na koniec najważniejsze. Wszystko, co do tej pory pokazałem, działa też z prawdziwym robotem. Na górnym pasku jest przełącznik **Robot**. Domyślnie jest na **Preview**, czyli nic nie idzie do robota. Przełączam na **LIVE**, ramka podglądu robi się czerwona, żeby było jasne, że teraz to na serio.

**[EKRAN]** Robot powoli przechodzi do postawy (napis Starting…), potem chodzi z padem.

Robot najpierw powoli przechodzi do postawy z ekranu, a dopiero gdy napis zmieni się z „Starting…” na „LIVE”, reaguje na gałki. Od tej chwili robi to samo co model: chodzi, skręca, przechyla się, odtwarza pozy i sekwencje.

Jest też kilka zabezpieczeń. Jeśli pad się rozłączy albo zamknę kartę przeglądarki, robot kończy krok i staje. Jeśli zmienię tryb, przełącznik sam się wyłącza.

Jedna ważna uwaga: ekran pokazuje to, co robot *ma* zrobić, a nie to, co faktycznie robi. Serwa nie odsyłają informacji zwrotnej, więc jeśli noga się zablokuje albo robot się poślizgnie, na ekranie tego nie zobaczymy.

---

## 12. Zakończenie (12:15–12:45)

**[EKRAN]** Robot chodzi, kamera odjeżdża. Ewentualnie ujęcie prawdziwego robota.

*Narracja:*
Podsumowując: w jednym oknie przeglądarki mogę przetestować chód, postawy, ruchy korpusu i stabilność, ułożyć własne pozy i sekwencje, a potem jednym przełącznikiem przenieść to wszystko na prawdziwego robota. Dzięki temu zanim cokolwiek ruszy się na stole, wiem już, czy ma to sens.

Jeśli macie pomysł, czego jeszcze ten robot powinien się nauczyć, napiszcie w komentarzu. Dzięki za obejrzenie i do zobaczenia w następnym odcinku!

---

## Wskazówki do nagrania

- Przed nagraniem ustaw postawę **Normal**, chód **trot** i kliknij **Reset position**, żeby start był czysty.
- Do sceny z postawami i przechyłem najlepiej działa kamera z boku lub z ukosa, a do stabilności widok **3D + 2D**.
- Do scen przesuwania gałek warto mieć widoczny panel **Controls** lub HUD w rogu, żeby widz widział, co jest wciśnięte.
- Kolejność 4 → 5 → 6 → 7 można nagrać jednym ciągłym ujęciem, wtedy film płynie naturalnie.
- Scenę z prawdziwym robotem nagraj z drugiej kamery i zmontuj obok ekranu (split screen).
