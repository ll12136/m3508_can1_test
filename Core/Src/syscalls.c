#include <errno.h>
#include <sys/stat.h>
#include <sys/types.h>

extern char _end;
static char *heap_end;

void *_sbrk(ptrdiff_t increment)
{
    if (heap_end == 0) {
        heap_end = &_end;
    }
    char *previous = heap_end;
    heap_end += increment;
    return previous;
}

int _close(int file) { (void)file; errno = EBADF; return -1; }
int _fstat(int file, struct stat *status)
{
    (void)file;
    status->st_mode = S_IFCHR;
    return 0;
}
int _isatty(int file) { (void)file; return 1; }
off_t _lseek(int file, off_t offset, int direction)
{
    (void)file; (void)offset; (void)direction; return 0;
}
ssize_t _read(int file, void *buffer, size_t length)

{
    (void)file; (void)buffer; (void)length; errno = EIO; return -1;
}
ssize_t _write(int file, const void *buffer, size_t length)
{
    (void)file; (void)buffer; return (ssize_t)length;
}
int _kill(int process, int signal)
{
    (void)process; (void)signal; errno = EINVAL; return -1;
}
int _getpid(void) { return 1; }
