from dataclasses import dataclass


@dataclass(frozen=True)
class OperationResult:
    """
    Otopilot işlemlerinin backend bağımsız sonucunu temsil eder.

    Bu sonuç, komutun servis tarafından kabul edilip edilmediğini
    bildirir. Fiziksel uçuş durumunun doğrulanması FSM'nin işidir.
    """

    success: bool
    message: str