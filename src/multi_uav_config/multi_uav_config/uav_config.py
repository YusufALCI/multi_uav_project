from dataclasses import dataclass
from typing import Tuple


@dataclass(frozen=True, slots=True)
class UAVConfig:
    """
    Bir İHA'nın statik kimlik ve MAVROS bağlantı yapılandırması.

    Canlı telemetri ve uçuş durumu bu sınıfta tutulmaz.
    """

    uav_id: int
    namespace: str

    sitl_instance: int
    system_id: int
    component_id: int

    udp_host: str
    mavros_udp_port: int

    def __post_init__(self) -> None:
        if self.uav_id < 1:
            raise ValueError("uav_id 1 veya daha büyük olmalıdır.")

        if self.namespace != f"uav{self.uav_id}":
            raise ValueError(
                f"UAV {self.uav_id} için namespace "
                f"'uav{self.uav_id}' olmalıdır."
            )

        if self.sitl_instance < 0:
            raise ValueError("sitl_instance negatif olamaz.")

        if not 1 <= self.system_id <= 255:
            raise ValueError("system_id 1 ile 255 arasında olmalıdır.")

        if not 1 <= self.component_id <= 255:
            raise ValueError("component_id 1 ile 255 arasında olmalıdır.")

        if not self.udp_host:
            raise ValueError("udp_host boş olamaz.")

        if not 1 <= self.mavros_udp_port <= 65535:
            raise ValueError("Geçersiz MAVROS UDP portu.")

    @property
    def mavros_fcu_url(self) -> str:
        """Mevcut MAVROS bağlantı biçimimize uygun FCU URL'si."""
        return f"udp://{self.udp_host}:{self.mavros_udp_port}@"


class UAVConfigFactory:
    """
    UAVConfig nesnelerini üretir.

    SITL, Gazebo, MAVROS veya ROS node başlatmaz.
    """

    DEFAULT_UDP_HOST = "127.0.0.1"

    DEFAULT_MAVROS_PORT = 14550
    MAVROS_PORT_STEP = 10

    DEFAULT_COMPONENT_ID = 1

    @classmethod
    def create_one(
        cls,
        uav_id: int,
        udp_host: str = DEFAULT_UDP_HOST,
        mavros_udp_port: int | None = None,
    ) -> UAVConfig:
        """
        Tek bir İHA'nın yapılandırmasını üretir.

        Varsayılan eşleşme:
            UAV 1 -> SITL 0, SYSID 1, UDP 14550
            UAV 2 -> SITL 1, SYSID 2, UDP 14560
            UAV 3 -> SITL 2, SYSID 3, UDP 14570
        """

        if uav_id < 1:
            raise ValueError("uav_id 1 veya daha büyük olmalıdır.")

        if mavros_udp_port is None:
            mavros_udp_port = (
                cls.DEFAULT_MAVROS_PORT
                + (uav_id - 1) * cls.MAVROS_PORT_STEP
            )

        return UAVConfig(
            uav_id=uav_id,
            namespace=f"uav{uav_id}",
            sitl_instance=uav_id - 1,
            system_id=uav_id,
            component_id=cls.DEFAULT_COMPONENT_ID,
            udp_host=udp_host,
            mavros_udp_port=mavros_udp_port,
        )

    @classmethod
    def create_many(
        cls,
        uav_count: int,
        udp_host: str = DEFAULT_UDP_HOST,
    ) -> Tuple[UAVConfig, ...]:
        """1'den başlayarak istenen sayıda UAV yapılandırması üretir."""

        if uav_count < 1:
            raise ValueError("uav_count en az 1 olmalıdır.")

        if uav_count > 255:
            raise ValueError("MAVLink SYSID sınırı aşıldı (255).")

        configs = tuple(
            cls.create_one(uav_id, udp_host)
            for uav_id in range(1, uav_count + 1)
        )

        cls._validate_unique_values(configs)
        return configs

    @staticmethod
    def _validate_unique_values(
        configs: Tuple[UAVConfig, ...],
    ) -> None:
        """Yapılandırmalar arasında kimlik ve port çakışması olmadığını kontrol eder."""

        system_ids = [config.system_id for config in configs]
        sitl_instances = [config.sitl_instance for config in configs]
        namespaces = [config.namespace for config in configs]
        udp_ports = [config.mavros_udp_port for config in configs]

        if len(system_ids) != len(set(system_ids)):
            raise ValueError("Tekrarlanan MAVLink system_id bulundu.")

        if len(sitl_instances) != len(set(sitl_instances)):
            raise ValueError("Tekrarlanan SITL instance bulundu.")

        if len(namespaces) != len(set(namespaces)):
            raise ValueError("Tekrarlanan namespace bulundu.")

        if len(udp_ports) != len(set(udp_ports)):
            raise ValueError("Tekrarlanan MAVROS UDP portu bulundu.")