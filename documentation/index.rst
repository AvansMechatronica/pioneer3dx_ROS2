Pioneer 3DX met ROS 2 Jazzy
===========================

Deze documentatie beschrijft hoe je de omgebouwde Pioneer P3-DX robot gebruikt met ROS 2 Jazzy:
installeren, simuleren, de echte robot starten, besturen, een kaart maken en navigeren.
In de bijlage staat hoe een originele P3-DX wordt omgebouwd.

Nieuw? Begin met de :doc:`Inleiding <documentation/summary>`, het :doc:`Systeemoverzicht <documentation/system_overview/README>`
en de :doc:`Snelstart <documentation/quickstart>`.

.. note::
   Dit is een open-source project dat wordt gebruikt in courses van Avans Hogeschool.
   Bijdragen in de vorm van code, documentatie of feedback zijn welkom via de
   `GitHub-repository <https://github.com/AvansMechatronica/pioneer3dx_ROS2>`_.

   `Vrijwillige donatie voor dit project <https://www.paypal.com/donate/?business=HG6WLGFWKCANG&no_recurring=1&item_name=Pioneer+3DX+ROS2+development&currency_code=EUR>`_


.. toctree::
   :maxdepth: 2
   :caption: Aan de slag

   documentation/summary.md
   documentation/system_overview/README.md
   documentation/quickstart.md
   documentation/whats_new.md

.. toctree::
   :maxdepth: 2
   :caption: Installatie

   documentation/installation.md
   documentation/raspberry_pi_image.md
   documentation/raspberry_pi_installation.md
   documentation/raspberry_pi_hotspot/README.md
   documentation/rplidar/README.md

.. toctree::
   :maxdepth: 2
   :caption: Gebruik

   documentation/simulation.md
   documentation/real_robot_setup.md
   documentation/teleoperation.md
   documentation/file_transfer.md
   documentation/mapping.md
   documentation/navigation.md

.. toctree::
   :maxdepth: 2
   :caption: Naslag

   documentation/packages.md
   documentation/troubleshooting.md
   documentation/faq.md

.. toctree::
   :maxdepth: 2
   :caption: Bijlage: robot ombouwen

   documentation/robot_migration.md


Licentie
========
De documentatie valt onder `CC BY-NC-SA 4.0 <https://creativecommons.org/licenses/by-nc-sa/4.0/>`_.
De broncode valt onder de Apache 2.0-licentie (zie de headers van de bestanden).
Voor het ontwerp van het processorbord gelden aparte voorwaarden, zie :doc:`Robot ombouwen <documentation/robot_migration>`.
